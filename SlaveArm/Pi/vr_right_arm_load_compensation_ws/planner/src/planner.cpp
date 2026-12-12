#include "standalone.hpp"

#include <ompl/base/goals/GoalStates.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/spaces/SO2StateSpace.h>
#include <ompl/geometric/PathSimplifier.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ruckig/ruckig.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace right_arm
{
namespace
{
namespace ob = ompl::base;
namespace og = ompl::geometric;
namespace geo = arm_v2_cat::geometric;

constexpr double tau = 6.28318530717958647692;

double elapsed(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

double angle_near(double angle, double reference)
{
    return reference + std::remainder(angle - reference, tau);
}

Joints arm_joints(const Snapshot &snapshot, const geo::Chain &chain)
{
    Joints positions;
    for (int i = 0; i < 7; ++i) { positions[i] = snapshot.at(chain.names()[i]); }
    return positions;
}

Joints decode(const ob::State *state, bool wraps)
{
    const auto *data = state->as<ob::CompoundState>();
    Joints joints;
    for (int i = 0; i < (wraps ? 6 : 7); ++i)
    {
        joints[i] = data->as<ob::RealVectorStateSpace::StateType>(0)->values[i];
    }
    if (wraps) { joints[6] = data->as<ob::SO2StateSpace::StateType>(1)->value; }
    return joints;
}

void encode(ob::State *state, const Joints &joints, bool wraps)
{
    auto *data = state->as<ob::CompoundState>();
    for (int i = 0; i < (wraps ? 6 : 7); ++i)
    {
        data->as<ob::RealVectorStateSpace::StateType>(0)->values[i] = joints[i];
    }
    if (!wraps) { return; }
    double angle = std::remainder(joints[6], tau);
    if (angle == tau / 2.0) { angle = -tau / 2.0; }
    data->as<ob::SO2StateSpace::StateType>(1)->value = angle;
}

/** Time each straight joint segment with one shared Ruckig phase. This preserves
 * the checked geometry and stops at direction changes, including the endpoint.
 * Only a blocked sample permits a detour. Cancellation and timing errors propagate.
 */
bool time_path(Plan &plan, const std::vector<Joints> &path, const Joints &velocity,
               double acceleration, double jerk, const std::function<bool(const Joints &, std::string *)> &valid,
               double check_step, std::string &reason)
{
    constexpr double sample_time = 0.01;
    if (plan.samples.empty()) { plan.samples.push_back({0., path.front(), Joints::Zero(), Joints::Zero()}); }
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        const Joints delta = path[i] - path[i-1];
        if (delta.cwiseAbs().maxCoeff() < 1e-12) { continue; }
        ruckig::InputParameter<1> input;
        input.current_position = {0.0};
        input.current_velocity = {0.0};
        input.current_acceleration = {0.0};
        input.target_position = {1.0};
        input.target_velocity = {0.0};
        input.target_acceleration = {0.0};
        input.max_velocity = {(velocity.array() / delta.cwiseAbs().array()).minCoeff()};
        input.max_acceleration = {acceleration / delta.cwiseAbs().maxCoeff()};
        input.max_jerk = {jerk / delta.cwiseAbs().maxCoeff()};
        ruckig::Ruckig<1> generator;
        ruckig::Trajectory<1> trajectory;
        if (generator.calculate(input, trajectory) < ruckig::Result::Working)
        {
            throw std::runtime_error("Ruckig rejected a planned segment");
        }
        const int steps = std::max(1, static_cast<int>(std::ceil(trajectory.get_duration() / sample_time)));
        const double start_time = plan.samples.back().time;
        for (int n = 1; n <= steps; ++n)
        {
            const double t = trajectory.get_duration() * n / steps;
            std::array<double, 1> position{}, speed{}, accel{};
            trajectory.at_time(t, position, speed, accel);
            const Joints q = n == steps ? path[i] : (path[i-1] + std::clamp(position[0], 0., 1.) * delta).eval();
            const Joints prev = plan.samples.back().position;
            const int subdivisions = std::max(1, static_cast<int>(std::ceil((q - prev).cwiseAbs().maxCoeff() / check_step)));
            for (int s = 1; s <= subdivisions; ++s)
            {
                const Joints point = s == subdivisions ? q : (prev + (static_cast<double>(s) / subdivisions) * (q - prev)).eval();
                if (!valid(point, &reason)) { return false; }
            }
            plan.samples.push_back({start_time + t, q, n == steps ? Joints::Zero().eval() : (delta * speed[0]).eval(),
                                    n == steps ? Joints::Zero().eval() : (delta * accel[0]).eval()});
        }
    }
    return true;
}
} // namespace

Plan plan(Scene &scene, const YAML::Node &policy, const YAML::Node &request,
          const StateValidity &validity, const std::function<void()> &check)
{
    const std::string side = request["arm"].as<std::string>();
    if (side != "right") { throw std::invalid_argument("arm must be right"); }
    const std::string mode = request["mode"].as<std::string>();
    if (mode != "pose" && mode != "initial" && mode != "joint")
    {
        throw std::invalid_argument("mode must be pose, initial or joint");
    }
    const geo::Chain chain(scene.robot(), side + "_tool0", side + "_base_link");
    Snapshot state = scene.snapshot(request["joints"]);
    const Joints start = arm_joints(state, chain);
    if (!validity) { scene.set_obstacles(request["obstacles"]); }
    std::size_t collision_checks = 0;
    const auto valid = [&](std::string *reason) {
        if (check) { check(); }
        ++collision_checks;
        return validity ? validity(state, reason) : scene.valid(state, reason);
    };
    std::string reason;
    if (!valid(&reason)) { throw std::runtime_error("Invalid start: " + reason); }
    const auto collision_free = [&](const Joints &joints, std::string *why = nullptr) {
        for (int i = 0; i < 7; ++i) { state.at(chain.names()[i]) = joints[i]; }
        return valid(why);
    };

    const auto positive = [&](const char *name) {
        const auto value = policy[name].as<double>();
        if (!std::isfinite(value) || value <= 0.0) { throw std::invalid_argument(std::string("Invalid policy: ") + name); }
        return value;
    };
    const auto scale = [&](const char *name) {
        const double value = request[name] ? request[name].as<double>() : 1.0;
        if (!std::isfinite(value) || value <= 0.0 || value > 1.0)
        {
            throw std::invalid_argument(std::string("Invalid scale: ") + name);
        }
        return value;
    };
    const double velocity_scale = scale("velocity_scale"), acceleration_scale = scale("acceleration_scale");
    const double resolution = positive("trajectory_check_step_rad");
    // Older captured return requests used a bounded seventh joint. Use their
    // archived limits verbatim; current continuous wrists use OMPL's SO(2) metric.
    const bool wraps = scene.robot().getJoint(chain.names()[6])->type == urdf::Joint::CONTINUOUS;
    Plan result;
    const auto ik_start = Clock::now();
    std::vector<Joints> candidates;
    if (mode == "pose")
    {
        const auto target = read_pose(request["target"]);
        geo::Options options;
        options.position_only = request["position_only"].as<bool>(false);
        options.position_tolerance = positive("position_threshold");
        options.orientation_tolerance = positive("orientation_threshold");
        if (request["position_tolerance"]) { options.position_tolerance = std::min(options.position_tolerance, request["position_tolerance"].as<double>()); }
        if (request["orientation_tolerance"]) { options.orientation_tolerance = std::min(options.orientation_tolerance, request["orientation_tolerance"].as<double>()); }
        options.iterations = policy["geometric_iterations"].as<int>();
        const auto maximum = policy["pose_ik_candidates"].as<std::size_t>();
        const auto restarts = policy["geometric_restarts"].as<int>();
        if (maximum == 0 || restarts < 1 || options.iterations < 1)
        {
            throw std::invalid_argument("IK candidate, restart and iteration limits must be positive");
        }
        // A rejected solution makes the existing solver try the next deterministic seed.
        // Collect distinct valid postures as a goal set for a single RRT-Connect search.
        std::string rejected_by;
        options.accept = [&](const Joints &q) {
            if (!collision_free(q, &rejected_by)) { return false; }
            const bool is_new = std::none_of(candidates.begin(), candidates.end(), [&](const Joints &old) {
                return (old - q).cwiseAbs().maxCoeff() < 0.05;
            });
            if (is_new) { candidates.push_back(q); }
            return candidates.size() >= maximum;
        };
        options.timeout_s = positive("pose_local_ik_timeout_s");
        options.restarts = 1;
        chain.solve(target, start, options);
        options.timeout_s = positive("pose_global_ik_timeout_s");
        options.restarts = restarts;
        if (candidates.size() < maximum) { chain.solve(target, start, options); }
        if (candidates.empty()) {
            if (!rejected_by.empty()) throw std::runtime_error("IK candidates rejected: " + rejected_by);
            throw std::runtime_error("IK search exhausted without a solution within its budget");
        }
    }
    else
    {
        Joints goal = arm_joints(scene.initial(), chain);
        if (mode == "joint")
        {
            const auto values = request["target"].as<std::vector<double>>();
            if (values.size() != 7) { throw std::invalid_argument("Expected seven goal joint angles"); }
            goal = Eigen::Map<const Joints>(values.data());
        }
        if (!collision_free(goal, &reason)) { throw std::runtime_error("Invalid destination: " + reason); }
        candidates.push_back(goal);
    }
    result.ik_ms = mode == "pose" ? elapsed(ik_start) : 0.0;
    result.goals = candidates.size();

    Joints velocity;
    for (int i = 0; i < 7; ++i)
    {
        velocity[i] = velocity_scale * std::min(positive("max_velocity_rad_s"), scene.robot().getJoint(chain.names()[i])->limits->velocity);
    }
    const double acceleration = acceleration_scale * positive("max_acceleration_rad_s2");
    const double jerk = positive("max_jerk_rad_s3");
    // Test the closest IK branch first. Interpolate the continuous wrist on its
    // nearest turn, just as the OMPL path decoder does. Validate the exact timed
    // samples once, including subdivisions between samples, before exposing them.
    for (auto &goal : candidates) {
        if (wraps) { goal[6] = angle_near(goal[6], start[6]); }
    }
    const auto nearest = std::min_element(candidates.begin(), candidates.end(),
        [&](const Joints &a, const Joints &b) { return (a - start).squaredNorm() < (b - start).squaredNorm(); });
    const auto direct_start = Clock::now();
    if (time_path(result, {start, *nearest}, velocity, acceleration, jerk, collision_free, resolution, reason)) {
        result.waypoints = 2;
        result.timing_ms = elapsed(direct_start);
        result.collision_checks = collision_checks;
        return result;
    }
    // Discard every partial sample. Only detours consume the RRT search budget,
    // and all IK branches remain eligible under the caller's overall deadline.
    result.samples.clear();
    result.timing_ms = elapsed(direct_start);
    const auto search_start = Clock::now();
    const int dimensions = wraps ? 6 : 7;
    auto bounded = std::make_shared<ob::RealVectorStateSpace>(dimensions);
    ob::RealVectorBounds bounds(dimensions);
    for (int i = 0; i < dimensions; ++i)
    {
        if (!std::isfinite(chain.lower()[i]) || !std::isfinite(chain.upper()[i]) ||
            chain.lower()[i] >= chain.upper()[i])
        {
            throw std::runtime_error("Invalid bounded arm-joint limits");
        }
        bounds.setLow(i, chain.lower()[i]);
        bounds.setHigh(i, chain.upper()[i]);
    }
    bounded->setBounds(bounds);
    bounded->setLongestValidSegmentFraction(resolution / bounded->getMaximumExtent());
    auto space = std::make_shared<ob::CompoundStateSpace>();
    space->addSubspace(bounded, 1.0);
    if (wraps)
    {
        auto continuous = std::make_shared<ob::SO2StateSpace>();
        continuous->setLongestValidSegmentFraction(resolution / continuous->getMaximumExtent());
        space->addSubspace(continuous, 1.0);
    }
    space->lock();
    auto si = std::make_shared<ob::SpaceInformation>(space);
    auto search_expires = Clock::time_point::max();
    si->setStateValidityChecker([&](const ob::State *node) {
        return Clock::now() < search_expires && collision_free(decode(node, wraps));
    });
    si->setup();
    auto goals = std::make_shared<ob::GoalStates>(si);

    auto problem = std::make_shared<ob::ProblemDefinition>(si);
    ob::ScopedState<> state_start(space), state_goal(space);
    encode(state_start.get(), start, wraps);
    problem->addStartState(state_start.get());
    for (const auto &goal : candidates)
    {
        encode(state_goal.get(), goal, wraps);
        goals->addState(state_goal.get());
    }
    problem->setGoal(goals);
    auto planner = std::make_shared<og::RRTConnect>(si);
    planner->setRange(positive("rrt_connect_range_rad"));
    planner->setProblemDefinition(problem);
    planner->setup();
    const double deadline = positive("pose_planning_attempt_time_s");
    search_expires = search_start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(deadline));
    const ob::PlannerTerminationCondition stop([&]() { return Clock::now() >= search_expires; });
    if (planner->solve(stop) != ob::PlannerStatus::EXACT_SOLUTION)
    {
        throw std::runtime_error("直线路径受阻：" + reason + "；OMPL 在 " +
            std::to_string(static_cast<int>(deadline * 1000.)) + " ms 内未找到完整绕行路径。");
    }
    auto path = std::dynamic_pointer_cast<og::PathGeometric>(problem->getSolutionPath());
    if (!path || path->getStateCount() == 0) { throw std::runtime_error("Empty OMPL path"); }
    // Remove intermediate vertices only when OMPL validates the replacement edge.
    // Keep the resulting geometry piecewise linear for exact Ruckig timing.
    if (path->getStateCount() > 2 && !stop())
    {
        og::PathSimplifier simplifier(si);
        simplifier.reduceVertices(*path, 8, 3);
    }
    result.search_ms = elapsed(search_start);

    std::vector<Joints> waypoints{start};
    for (std::size_t i = 1; i < path->getStateCount(); ++i)
    {
        auto q = decode(path->getState(i), wraps);
        if (wraps) { q[6] = angle_near(q[6], waypoints.back()[6]); }
        waypoints.push_back(q);
    }
    result.waypoints = waypoints.size();
    const auto timing_start = Clock::now();
    if (!time_path(result, waypoints, velocity, acceleration, jerk, collision_free, resolution, reason)) {
        throw std::runtime_error("Timed path rejected: " + reason);
    }
    result.timing_ms += elapsed(timing_start);
    result.collision_checks = collision_checks;
    return result;
}
void append_cartesian_approach(Plan &result, Scene &scene, Snapshot snapshot, const YAML::Node &policy,
    const std::string &side, const std::vector<Joints> &path, double velocity_scale,
    double acceleration_scale, double position_tolerance, double orientation_tolerance,
    const std::function<void()> &check)
{
    if (path.empty() || result.samples.empty() ||
        (path.front() - result.samples.back().position).cwiseAbs().maxCoeff() > 1e-9) {
        throw std::invalid_argument("Approach does not start at the verified pregrasp endpoint");
    }
    const geo::Chain chain(scene.robot(), side + "_tool0", side + "_base_link");
    const auto started = Clock::now();
    const auto checks = scene.checks();
    constexpr unsigned contact = 1u;
    const auto valid = [&](const Joints &joints, std::string *why = nullptr) {
        if (check) { check(); }
        for (std::size_t i = 0; i < chain.names().size(); ++i) { snapshot.at(chain.names()[i]) = joints[i]; }
        return scene.valid(snapshot, why, contact);
    };
    Joints velocity;
    for (int i = 0; i < 7; ++i) {
        velocity[i] = velocity_scale * std::min(policy["max_velocity_rad_s"].as<double>(),
            scene.robot().getJoint(chain.names()[i])->limits->velocity);
    }
    const double step = policy["trajectory_check_step_rad"].as<double>();
    const auto first_pose = chain.forward(path.front());
    const auto last_pose = chain.forward(path.back());
    const Eigen::Vector3d axis = last_pose.translation() - first_pose.translation();
    const Eigen::Quaterniond start_orientation(first_pose.linear()), end_orientation(last_pose.linear());
    const auto in_corridor = [&](const Joints &q, double &previous_projection) {
        const auto tool = chain.forward(q);
        const Eigen::Vector3d offset = tool.translation() - first_pose.translation();
        const double t = axis.squaredNorm() > 1e-12 ? std::clamp(offset.dot(axis) / axis.squaredNorm(), 0., 1.) : 0.;
        const bool forward = t + 1e-5 >= previous_projection;
        previous_projection = t;
        return forward && (offset - t * axis).norm() <= position_tolerance &&
            Eigen::Quaterniond(tool.linear()).angularDistance(start_orientation.slerp(t, end_orientation)) <= orientation_tolerance;
    };

    // Remove IK support points only when the replacement joint segment remains
    // in the Cartesian approach corridor and passes the same FCL checks.
    std::vector<Joints> simplified{path.front()};
    for (std::size_t from = 0; from + 1 < path.size();) {
        if (check) { check(); }
        std::size_t to = path.size() - 1;
        for (; to > from + 1; --to) {
            const Joints delta = path[to] - path[from];
            const int checks = std::max(static_cast<int>(to - from),
                static_cast<int>(std::ceil(delta.cwiseAbs().maxCoeff() / step)));
            bool inside = true;
            double projection = 0.;
            for (int i = 0; i <= checks && inside; ++i) {
                inside = in_corridor(path[from] + (static_cast<double>(i) / checks) * delta, projection);
            }
            if (!inside) { continue; }
            for (int i = 1; i <= checks && inside; ++i) {
                inside = valid(path[from] + (static_cast<double>(i) / checks) * delta);
            }
            if (inside) { break; }
        }
        simplified.push_back(path[to]);
        from = to;
    }

    result.contact_from_s = result.samples.back().time;
    std::string reason;
    if (!time_path(result, simplified, velocity, acceleration_scale * policy["max_acceleration_rad_s2"].as<double>(),
                   policy["max_jerk_rad_s3"].as<double>(), valid, step, reason)) {
        throw std::runtime_error("Timed path rejected: " + reason);
    }
    result.waypoints += simplified.size() - 1;
    result.collision_checks += scene.checks() - checks;
    result.timing_ms += elapsed(started);
}
} // namespace right_arm
