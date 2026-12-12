#include "load_control.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

extern "C" {
#include "arm_cartesian_impedance.h"
#include "arm_dynamics_compensation.h"
#include "osqp.h"
#include "load_workspace.h"
}

namespace right_arm::load {
namespace {

constexpr double gravity_m_s2 = 9.80665;
const Wrench wrench_scale = (Wrench() << 1., 1., 1., .20, .20, .20).finished();
using TorqueMap = Eigen::Matrix<double, 7, 6>;

Wrench pose_error(const Pose& goal, const Pose& actual)
{
    const Eigen::AngleAxisd angle(goal.rotation * actual.rotation.conjugate());
    Wrench result;
    result << goal.position - actual.position, angle.axis() * angle.angle();
    return result;
}

double feasible_fraction(const Joint& effort, const Joint& lower, const Joint& upper)
{
    double fraction = 1.;
    for (int i = 0; i < effort.size(); ++i) {
        if (effort[i] > upper[i]) { fraction = std::min(fraction, upper[i] / effort[i]); }
        if (effort[i] < lower[i]) { fraction = std::min(fraction, lower[i] / effort[i]); }
    }
    return fraction;
}

/** Project a Cartesian wrench onto the seven directional torque intervals. */
Wrench allocate(const Jacobian& jac, const Wrench& request, const Joint& lo, const Joint& hi,
                unsigned& solves)
{
    const Joint demand = jac.transpose() * request;
    const double fallback = feasible_fraction(demand, lo, hi);
    if (fallback == 1.) { return request; }

    // Generated OSQP storage is static. Serialize calls within a process and
    // clear the seed so unrelated controller instances cannot share QP state.
    static std::mutex solver_mutex;
    const std::lock_guard<std::mutex> guard(solver_mutex);
    ++solves;
    const Eigen::Matrix<OSQPFloat, 7, 6> a = (jac.transpose() * wrench_scale.asDiagonal()).cast<OSQPFloat>();
    const Eigen::Matrix<OSQPFloat, 6, 1> g = (-request.cwiseQuotient(wrench_scale)).cast<OSQPFloat>();
    const Eigen::Matrix<OSQPFloat, 7, 1> lower = lo.cast<OSQPFloat>();
    const Eigen::Matrix<OSQPFloat, 7, 1> upper = hi.cast<OSQPFloat>();
    osqp_cold_start(&load_solver);
    if (osqp_update_data_mat(&load_solver, nullptr, nullptr, 0, a.data(), nullptr, static_cast<OSQPInt>(a.size())) != 0 ||
        osqp_update_data_vec(&load_solver, g.data(), lower.data(), upper.data()) != 0 ||
        osqp_solve(&load_solver) != 0 ||
        (load_solver.info->status_val != OSQP_SOLVED && load_solver.info->status_val != OSQP_SOLVED_INACCURATE)) {
        return fallback * request;
    }
    const Wrench result = Eigen::Map<const Eigen::Matrix<OSQPFloat, 6, 1>>(load_solver.solution->x)
                              .cast<double>().cwiseProduct(wrench_scale);
    if (!result.allFinite()) { return fallback * request; }
    return feasible_fraction(jac.transpose() * result, lo, hi) * result;
}

std::optional<std::pair<Joint, Pose>> project(Joint q, const Pose& goal, const Tuning& tuning)
{
    for (int i = 0; i < 5; ++i) {
        const Pose actual = forward(q);
        const Wrench error = pose_error(goal, actual);
        if (error.norm() < 7.e-7) {
            if ((q.array() >= tuning.low.array()).all() && (q.array() <= tuning.high.array()).all()) {
                return std::make_pair(q, actual);
            }
            return std::nullopt;
        }
        Eigen::JacobiSVD<Jacobian> svd(actual.jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);
        svd.setThreshold(1.e-5);
        q += svd.solve(error);
    }
    return std::nullopt;
}

std::pair<double, double> headroom(const Joint& q, const Pose& pose, const Wrench& direction,
                                   double payload, const Eigen::Vector3d& com, const Joint& continuous)
{
    Joint support = gravity(q);
    const Eigen::Vector3d relative_com = pose.rotation * com;
    if (payload != 0.) {
        for (int i = 0; i < support.size(); ++i) {
            support[i] += payload * gravity_m_s2 *
                (pose.jacobian(2, i) + pose.jacobian.template block<3, 1>(3, i).cross(relative_com).z());
        }
    }
    const Joint torque = pose.jacobian.transpose() * direction;
    double multiplier = std::numeric_limits<double>::infinity();
    for (int i = 0; i < torque.size(); ++i) {
        if (std::abs(torque[i]) > 1.e-9) {
            const double room = torque[i] > 0. ? continuous[i] - support[i] : continuous[i] + support[i];
            multiplier = std::min(multiplier, room / std::abs(torque[i]));
        }
    }
    return {std::max(0., multiplier), (support + torque).cwiseAbs().cwiseQuotient(continuous).maxCoeff()};
}

bool clear_segment(const CollisionCheck& clear, const Joint& start, const Joint& end,
                   const Eigen::Vector2d& fingers)
{
    if (!clear || (start - end).squaredNorm() < 1.e-18) { return true; }
    Angles a, b;
    a << start, fingers;
    b << end, fingers;
    return clear(a, b);
}

}  // namespace

Pose forward(const Joint& q)
{
    const Eigen::Matrix<float, 7, 1> angles = q.cast<float>();
    ArmTcpPose_t pose;
    float jac[6][7];
    ArmTcp_Kinematics(angles.data(), &pose, jac);
    return {Eigen::Map<Eigen::Vector3f>(pose.p).cast<double>(),
            Eigen::Map<const Eigen::Quaternionf>(pose.xyzw).cast<double>().normalized(),
            Eigen::Map<Eigen::Matrix<float, 6, 7, Eigen::RowMajor>>(&jac[0][0]).cast<double>()};
}

Joint gravity(const Joint& q)
{
    const Eigen::Matrix<float, 7, 1> angles = q.cast<float>();
    Eigen::Matrix<float, 7, 1> torque;
    if (!ArmGravityCompensation_CalculateFitted(angles.data(), torque.data())) {
        throw std::invalid_argument("Invalid joint angles for measured gravity");
    }
    return torque.cast<double>();
}

LoadControl::LoadControl(const Tuning& tuning) : tuning_(tuning) {}

void LoadControl::reset()
{
    bias_.setZero();
    wrench_.setZero();
    stamp_.reset();
    receipt_.reset();
}

const Wrench& LoadControl::bias() const { return bias_; }
const Wrench& LoadControl::wrench() const { return wrench_; }
unsigned LoadControl::qp_solves() const { return solves_; }

Joint LoadControl::step(const Feedback& feedback, const Joint& reference, const Joint& speed,
                        const Wrench& stiffness, const Wrench& damping)
{
    if (!std::isfinite(feedback.stamp_s) || !feedback.position.allFinite() ||
        !feedback.speed.allFinite() || !feedback.base.allFinite() || !feedback.support.allFinite() ||
        !feedback.sent.allFinite() || !feedback.accepted.allFinite() || !reference.allFinite() ||
        !speed.allFinite() || !stiffness.allFinite() || !damping.allFinite()) {
        throw std::invalid_argument("Nonfinite load control input");
    }
    if (stamp_ && feedback.stamp_s <= *stamp_) { throw std::invalid_argument("Nonmonotonic feedback"); }
    if (stamp_ && feedback.stamp_s - *stamp_ > .150) { reset(); }
    const double dt = stamp_ ? feedback.stamp_s - *stamp_ : .005;
    stamp_ = feedback.stamp_s;
    const Pose actual = forward(feedback.position);
    const Pose goal = forward(reference);
    const Wrench error = pose_error(goal, actual);
    const Wrench twist_error = goal.jacobian * speed - actual.jacobian * feedback.speed;
    Wrench fast = stiffness.cwiseProduct(error) + damping.cwiseProduct(twist_error);
    const Wrench held = bias_.cwiseQuotient(wrench_scale);
    const double strength = held.norm();
    const Wrench direction = held / std::max(1.e-9, strength);
    const double return_speed = std::min(0., twist_error.cwiseProduct(wrench_scale).dot(direction));
    fast += (tuning_.return_damping * strength / (1. + strength) * return_speed) *
        direction.cwiseProduct(wrench_scale);
    if (feedback.receipt && feedback.receipt != receipt_) {
        Eigen::JacobiSVD<TorqueMap> svd(actual.jacobian.transpose(), Eigen::ComputeFullU | Eigen::ComputeFullV);
        svd.setThreshold(.03);
        bias_ += .25 * svd.solve(feedback.accepted - feedback.sent);
        receipt_ = feedback.receipt;
    }
    const Wrench bias_try = bias_ + dt * tuning_.integral_gain.cwiseProduct(error);
    const Wrench request = bias_try + fast;
    const Joint lower = (-tuning_.peak - feedback.base).cwiseMax(-tuning_.continuous - feedback.support)
                                                           .cwiseMin(0.);
    const Joint upper = (tuning_.peak - feedback.base).cwiseMin(tuning_.continuous - feedback.support)
                                                          .cwiseMax(0.);
    wrench_ = allocate(actual.jacobian, request, lower, upper, solves_);
    bias_ = bias_try + wrench_ - request;
    return actual.jacobian.transpose() * wrench_;
}

RedundantPosture::RedundantPosture(const Tuning& tuning) : tuning_(tuning) {}

void RedundantPosture::reset()
{
    seed_.reset();
    target_.reset();
    next_search_ = 0.;
}

PostureResult RedundantPosture::step(double stamp, double dt, const Joint& reference,
                                    const Wrench& correction, double payload,
                                    const Eigen::Vector3d& com, const Eigen::Vector2d& fingers,
                                    const CollisionCheck& clear)
{
    if (!(dt > 0. && std::isfinite(dt))) { throw std::invalid_argument("Invalid posture update interval"); }
    const Pose goal = forward(reference);
    const auto nearby = seed_ ? project(*seed_, goal, tuning_) : std::nullopt;
    const Joint current = nearby ? nearby->first : reference;
    const Pose actual = nearby ? nearby->second : goal;
    const double demand = correction.cwiseQuotient(wrench_scale).norm();
    const bool searched = stamp >= next_search_;
    if (searched) {
        next_search_ = stamp + tuning_.search_period;
        const double weight = demand / (1. + demand);
        Eigen::JacobiSVD<Jacobian> svd(actual.jacobian, Eigen::ComputeFullV);
        const Joint tangent = svd.matrixV().col(6) * tuning_.search_step;
        const std::array<Joint, 4> options{current, reference, current - tangent, current + tangent};
        double best_score = -std::numeric_limits<double>::infinity();
        target_ = current;
        for (const auto& option : options) {
            const auto candidate = project(option, goal, tuning_);
            if (!candidate || !clear_segment(clear, current, candidate->first, fingers)) { continue; }
            const auto [capacity, load] = headroom(candidate->first, candidate->second, correction,
                                                   payload, com, tuning_.continuous);
            const double margin = 1. / (1. + capacity);
            const double score = -weight * (load * load + margin * margin) -
                tuning_.distance_cost * (candidate->first - current).squaredNorm();
            if (score > best_score) {
                best_score = score;
                target_ = candidate->first;
            }
        }
    }
    const auto target = target_ ? project(*target_, goal, tuning_) : std::nullopt;
    Joint step = target ? Joint(-std::expm1(-dt / tuning_.smoothing) * (target->first - current)) : Joint::Zero();
    const double speed = tuning_.posture_speed * demand / (tuning_.demand_scale + demand);
    step *= std::min(1., dt * speed / std::max(1.e-12, step.norm()));
    auto result = project(current + step, goal, tuning_);
    if (!result || !clear_segment(clear, current, result->first, fingers)) {
        result = std::make_pair(current, actual);
    }
    seed_ = result->first;
    const double capacity = headroom(result->first, result->second, correction, payload, com, tuning_.continuous).first;
    const double nominal = headroom(reference, goal, correction, payload, com, tuning_.continuous).first;
    return {result->first, (result->first - current) / dt,
            std::isfinite(nominal) ? nominal * demand : 0.,
            std::isfinite(capacity) ? capacity * demand : 0., searched};
}

}  // namespace right_arm::load
