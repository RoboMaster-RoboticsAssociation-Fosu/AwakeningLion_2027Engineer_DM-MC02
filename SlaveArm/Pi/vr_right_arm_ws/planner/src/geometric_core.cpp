#include <limits>
#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <algorithm>
#include <arm_v2_cat_kinematics/geometric_core.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace arm_v2_cat::geometric
{
namespace
{
/** Convert the URDF origin verbatim, including CAD offsets and non-ideal axis alignment. */
Eigen::Isometry3d origin(const urdf::Pose &p)
{
    auto t = Eigen::Isometry3d::Identity();
    t.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    t.linear() = Eigen::Quaterniond(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z)
                     .normalized()
                     .toRotationMatrix();
    return t;
}
/** SO(3) logarithm in the base frame; Euler-angle subtraction is never used. */
Eigen::Vector3d rotation_error(const Eigen::Matrix3d &target, const Eigen::Matrix3d &current)
{
    const Eigen::AngleAxisd angle(target * current.transpose());
    return angle.angle() * angle.axis();
}
} // namespace
Chain::Chain(const urdf::ModelInterface &model, const std::string &tip, const std::string &base)
{
    auto link = model.getLink(tip);
    if (!link)
    {
        throw std::invalid_argument("Missing TCP: " + tip);
    }
    std::vector<urdf::JointConstSharedPtr> path;
    while (link->name != base && link->parent_joint)
    {
        path.push_back(link->parent_joint);
        link = link->getParent();
    }
    if (!base.empty() && link->name != base)
    {
        throw std::invalid_argument("TCP is not connected to the selected arm base: " + base);
    }
    std::reverse(path.begin(), path.end());
    auto accumulated = Eigen::Isometry3d::Identity();
    std::size_t index = 0;
    for (const auto &joint : path)
    {
        accumulated = accumulated * origin(joint->parent_to_joint_origin_transform);
        if (joint->type == urdf::Joint::FIXED)
        {
            continue;
        }
        if (index >= 7 || (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS) || !joint->limits)
        {
            throw std::invalid_argument("Expected exactly seven rotational arm joints with valid dynamic limits.");
        }
        origins_[index] = accumulated;
        accumulated.setIdentity();
        axes_[index] = Eigen::Vector3d(joint->axis.x, joint->axis.y, joint->axis.z).normalized();
        names_[index] = joint->name;
        // Continuous axes have no position bound. Search restarts cover one period around the seed;
        // accepted solutions retain the nearest winding rather than imposing artificial +/-pi stops.
        continuous_[index] = joint->type == urdf::Joint::CONTINUOUS;
        lower_[index] = continuous_[index] ? -std::numeric_limits<double>::infinity() : joint->limits->lower;
        upper_[index] = continuous_[index] ? std::numeric_limits<double>::infinity() : joint->limits->upper;
        ++index;
    }
    if (index != 7)
    {
        throw std::invalid_argument("Expected seven arm joints.");
    }
    tool_ = accumulated;
}
Eigen::Isometry3d Chain::frames(const Joints &q, std::array<Eigen::Vector3d, 7> &points,
                                std::array<Eigen::Vector3d, 7> &axes) const
{
    auto t = Eigen::Isometry3d::Identity();
    for (int i = 0; i < 7; ++i)
    {
        t = t * origins_[i];
        points[i] = t.translation();
        axes[i] = t.linear() * axes_[i];
        t.linear() *= Eigen::AngleAxisd(q[i], axes_[i]).toRotationMatrix();
    }
    return t * tool_;
}
Eigen::Isometry3d Chain::forward(const Joints &q) const
{
    auto transform = Eigen::Isometry3d::Identity();
    for (int i = 0; i < 7; ++i)
    {
        transform = transform * origins_[i];
        transform.linear() *= Eigen::AngleAxisd(q[i], axes_[i]).toRotationMatrix();
    }
    return transform * tool_;
}
std::pair<Eigen::Vector3d, Eigen::Vector3d> Chain::shoulder_plane(const Joints &q) const
{
    std::array<Eigen::Vector3d, 7> pivots, axes;
    frames(q, pivots, axes);
    return {pivots[1], axes[1]};
}

Result Chain::solve(const Eigen::Isometry3d &target, const Joints &seed, const Options &o) const
{
    Result result;
    if (!target.matrix().allFinite() || !seed.allFinite() || !std::isfinite(o.timeout_s) ||
        o.timeout_s <= 0.0 || !std::isfinite(o.position_tolerance) ||
        !std::isfinite(o.orientation_tolerance) || !std::isfinite(o.reference_weight) ||
        o.reference_weight < 0.0 || o.position_tolerance <= 0.0 || o.orientation_tolerance <= 0.0 ||
        o.iterations < 1 || o.restarts < 1 ||
        (target.linear().transpose() * target.linear() - Eigen::Matrix3d::Identity()).norm() > 1e-6 ||
        std::abs(target.linear().determinant() - 1.0) > 1e-6)
    {
        result.status = Status::invalid_input;
        return result;
    }
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(o.timeout_s);
    const Joints reference = seed.cwiseMax(lower_).cwiseMin(upper_);
    double best_error = std::numeric_limits<double>::infinity();
    constexpr double length_scale = 0.2;
    std::array<Eigen::Vector3d, 7> points, axes;
    for (int restart = 0; restart < o.restarts && Clock::now() < deadline; ++restart)
    {
        Joints q = reference;
        // Deterministic restarts are only used after local continuation fails; no hidden global optimizer.
        if (restart > 0)
        {
            for (int i = 0; i < 7; ++i)
            {
                const double fraction =
                    std::fmod((restart + 0.5) * (0.618033988749895 + i * 0.13750352375), 1.0);
                q[i] = continuous_[i] ? reference[i] + (fraction - 0.5) * (2.0 * M_PI) :
                    lower_[i] + fraction * (upper_[i] - lower_[i]);
            }
        }
        // Two geometric CCD sweeps solve the exact single-axis circle alignment subproblem.
        // Maximize A*cos(delta)+B*sin(delta) for position and rotation-column alignment.
        // This is a geometric iterative solver, not a claim of whole-arm closed-form IK.
        for (int sweep = 0; sweep < (restart == 0 ? (o.refine_seed_only ? 0 : 1) : 3); ++sweep)
        {
            for (int i = 6; i >= 0; --i)
            {
                const auto t = frames(q, points, axes);
                const Eigen::Vector3d a = axes[i], r = t.translation() - points[i],
                                      d = target.translation() - points[i];
                double A = (r - a * a.dot(r)).dot(d), B = a.cross(r).dot(d);
                if (!o.position_only)
                {
                    for (int c = 0; c < 3; ++c)
                    {
                        const Eigen::Vector3d f = t.linear().col(c), g = target.linear().col(c);
                        A += length_scale * length_scale * (f - a * a.dot(f)).dot(g);
                        B += length_scale * length_scale * a.cross(f).dot(g);
                    }
                }
                const double cap = restart == 0 ? 0.04 : 0.35;
                const double preference = o.reference_weight * o.reference_weight * 0.1;
                A += preference * std::cos(reference[i] - q[i]);
                B += preference * std::sin(reference[i] - q[i]);
                const double delta = std::clamp(std::atan2(B, A), -cap, cap);
                q[i] = std::clamp(q[i] + delta, lower_[i], upper_[i]);
            }
        }
        double damping = 1e-5;
        for (int iteration = 0; iteration < o.iterations && Clock::now() < deadline; ++iteration)
        {
            ++result.iterations;
            const auto t = frames(q, points, axes);
            Eigen::Matrix<double, 6, 1> error;
            error.head<3>() = target.translation() - t.translation();
            const Eigen::Vector3d rotation = rotation_error(target.linear(), t.linear());
            error.tail<3>() =
                o.position_only ? Eigen::Vector3d::Zero().eval() : (length_scale * rotation).eval();
            const double cost = error.squaredNorm();
            if (cost < best_error)
            {
                best_error = cost;
                result.joints = q;
                result.position_error = error.head<3>().norm();
                result.orientation_error = rotation.norm();
            }
            if (error.head<3>().norm() <= o.position_tolerance &&
                (o.position_only || rotation.norm() <= o.orientation_tolerance))
            {
                for (int i=0; i<7; ++i) {
                    if (continuous_[i]) { q[i] = reference[i] + std::remainder(q[i]-reference[i], 2.0*M_PI); }
                }
                if (!o.accept || o.accept(q))
                {
                    result.joints = q;
                    result.position_error = error.head<3>().norm();
                    result.orientation_error = rotation.norm();
                    result.status = Status::success;
                    return result;
                }
                ++result.candidates_rejected;
                break;
            }
            // Bounded damped Newton refinement of the exact geometric residual.
            Eigen::Matrix<double, 6, 7> jacobian;
            for (int i = 0; i < 7; ++i)
            {
                jacobian.block<3, 1>(0, i) = axes[i].cross(t.translation() - points[i]);
                jacobian.block<3, 1>(3, i) =
                    o.position_only ? Eigen::Vector3d::Zero().eval() : (length_scale * axes[i]).eval();
            }
            const Eigen::Matrix<double, 6, 6> normal =
                jacobian * jacobian.transpose() + damping * Eigen::Matrix<double, 6, 6>::Identity();
            Joints delta = jacobian.transpose() * normal.ldlt().solve(error);
            // Preference acts in the task nullspace; it cannot substitute for position/orientation
            // acceptance.
            const Joints preference = reference - q;
            delta += o.reference_weight *
                     (preference - jacobian.transpose() * normal.ldlt().solve(jacobian * preference));
            if (!delta.allFinite())
            {
                break;
            }
            const double maximum = delta.cwiseAbs().maxCoeff();
            if (maximum > 0.35)
            {
                delta *= 0.35 / maximum;
            }
            bool improved = false;
            for (double scale : {1.0, 0.5, 0.25, 0.125})
            {
                const Joints candidate = (q + scale * delta).cwiseMax(lower_).cwiseMin(upper_);
                const auto next = forward(candidate);
                const double next_cost =
                    (target.translation() - next.translation()).squaredNorm() +
                    (o.position_only ? 0.0
                                     : length_scale * length_scale *
                                           rotation_error(target.linear(), next.linear()).squaredNorm());
                if (next_cost < cost)
                {
                    q = candidate;
                    improved = true;
                    damping = std::max(1e-9, damping * 0.5);
                    break;
                }
            }
            if (!improved)
            {
                damping *= 10.0;
                if (damping > 1.0)
                {
                    break;
                }
            }
        }
    }
    result.status = result.candidates_rejected ? Status::candidate_rejected : Status::exhausted;
    return result;
}
/** Explore only local task-nullspace posture changes. The geometric corrector restores the exact
 * task, and all candidates pass the caller's continuity/collision gate. This is local coordination,
 * not a global reachability proof or a license to jump between distant inverse branches.
 */
Result Chain::coordinate(const Eigen::Isometry3d &target, const Joints &seed, const Joints &initial,
                         const Joints &previous_increment, const Options &options) const
{
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(options.timeout_s);
    auto jacobian = [this, &options](const Joints &q) {
        std::array<Eigen::Vector3d, 7> points, axes;
        const auto t = frames(q, points, axes);
        Eigen::Matrix<double, 6, 7> j;
        for (int i = 0; i < 7; ++i) {
            j.block<3, 1>(0, i) = axes[i].cross(t.translation() - points[i]);
            j.block<3, 1>(3, i) = options.position_only ? Eigen::Vector3d::Zero().eval() : (0.2 * axes[i]).eval();
        }
        return j;
    };
    auto condition_cost = [&jacobian, &options](const Joints &q) {
        const Eigen::JacobiSVD<Eigen::Matrix<double, 6, 7>> svd(jacobian(q));
        const int row = options.position_only ? 2 : 5;
        // Soft penalty stays finite at singularities; pose acceptance is never relaxed.
        return 1.0 / (0.0025 + svd.singularValues()[row] * svd.singularValues()[row]);
    };
    auto posture_cost = [this, &seed, &initial, &previous_increment, &condition_cost](const Joints &q) {
        double limit = 0.0;
        for (int i = 0; i < 7; ++i) {
            if (continuous_[i]) { continue; }
            const double range = upper_[i] - lower_[i];
            const double margin = std::min(q[i] - lower_[i], upper_[i] - q[i]) / range;
            limit += 1.0 / (0.02 + std::max(0.0, margin));
        }
        Joints initial_error = q - initial;
        for (int i=0; i<7; ++i) {
            if (continuous_[i]) { initial_error[i] = std::remainder(initial_error[i], 2.0*M_PI); }
        }
        return 0.5 * (q - seed).squaredNorm() + 0.04 * initial_error.squaredNorm() +
            0.5 * (q - seed - previous_increment).squaredNorm() + 0.0005 * limit + 0.00005 * condition_cost(q);
    };
    Eigen::JacobiSVD<Eigen::Matrix<double, 6, 7>> svd(jacobian(seed), Eigen::ComputeFullV);
    const int rank = options.position_only ? 3 : 6;
    const auto nullspace = svd.matrixV().rightCols(7 - rank).eval();
    Joints initial_delta = initial - seed;
    for (int i=0; i<7; ++i) {
        if (continuous_[i]) { initial_delta[i] = std::remainder(initial_delta[i], 2.0*M_PI); }
    }
    Joints direction = 0.08 * initial_delta + 0.4 * previous_increment;
    for (int i = 0; i < 7; ++i) {
        if (!continuous_[i]) {
            const double lo = std::max(0.03, seed[i] - lower_[i]);
            const double hi = std::max(0.03, upper_[i] - seed[i]);
            direction[i] += 0.0005 * (1.0 / lo - 1.0 / hi);
        }
        Joints plus = seed, minus = seed; plus[i] += 1e-4; minus[i] -= 1e-4;
        direction[i] -= 0.00005 * (condition_cost(plus) - condition_cost(minus)) / 2e-4;
    }
    direction = nullspace * (nullspace.transpose() * direction);
    if (direction.cwiseAbs().maxCoeff() > 0.025) { direction *= 0.025 / direction.cwiseAbs().maxCoeff(); }
    Result best; double score = std::numeric_limits<double>::infinity();
    // Include both sides of the redundant direction to escape a local colliding posture without
    // a random/global restart. A change must improve the complete secondary score to be retained.
    for (int attempt = 0; attempt < 4; ++attempt) {
        Joints reference = seed;
        if (attempt == 0) { reference += direction; }
        if (attempt >= 2) { reference += (attempt == 2 ? 0.02 : -0.02) * nullspace.col(0); }
        reference = reference.cwiseMax(lower_).cwiseMin(upper_);
        Options local = options;
        local.restarts = 1; local.refine_seed_only = true;
        const double remaining = std::chrono::duration<double>(deadline - Clock::now()).count();
        if (remaining <= 0.0) { break; }
        local.timeout_s = std::min(remaining, options.timeout_s / 4.0);
        const auto candidate = solve(target, reference, local);
        best.candidates_rejected += candidate.candidates_rejected;
        if (candidate.status != Status::success) { continue; }
        const double merit = posture_cost(candidate.joints);
        if (merit + 1e-7 < score) { best = candidate; score = merit; }
    }
    return best;
}
} // namespace arm_v2_cat::geometric
