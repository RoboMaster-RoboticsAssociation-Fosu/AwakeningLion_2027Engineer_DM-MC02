#include "panel_planning.hpp"
#include "grasp_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_v2_cat::panel
{
namespace geo = arm_v2_cat::geometric;
using Clock = right_arm::Clock;

Eigen::Isometry3d transform(const geometry_msgs::msg::Pose &pose, bool position_only)
{
    Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
    value.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    if (!value.translation().allFinite() || (!position_only &&
        (!q.coeffs().allFinite() || std::abs(q.norm() - 1.) > .001))) {
        throw std::invalid_argument("目标 Pose 无效。");
    }
    if (!position_only) { value.linear() = q.normalized().toRotationMatrix(); }
    return value;
}

geometry_msgs::msg::Pose pose_message(const Eigen::Isometry3d &pose)
{
    geometry_msgs::msg::Pose message;
    message.position.x = pose.translation().x();
    message.position.y = pose.translation().y();
    message.position.z = pose.translation().z();
    const Eigen::Quaterniond q(pose.linear());
    message.orientation.x = q.x();
    message.orientation.y = q.y();
    message.orientation.z = q.z();
    message.orientation.w = q.w();
    return message;
}

namespace
{
void set_pose(YAML::Node &request, const Eigen::Isometry3d &pose)
{
    const Eigen::Quaterniond q(pose.linear());
    request["mode"] = "pose";
    request["target"]["xyz"] = std::vector<double>{pose.translation().x(), pose.translation().y(), pose.translation().z()};
    request["target"]["xyzw"] = std::vector<double>{q.x(), q.y(), q.z(), q.w()};
}

std::vector<double> values(const Joints &q) { return {q.data(), q.data() + q.size()}; }

std::vector<double> pitches(double centre, double tolerance, int count)
{
    if (!std::isfinite(centre) || !std::isfinite(tolerance) || tolerance < 0 || count < 3 || count % 2 != 1) {
        throw std::invalid_argument("抓取角度或采样数无效。");
    }
    std::vector<double> result{centre};
    if (tolerance == 0.) { return result; }
    for (int i = 1; i <= count / 2; ++i) {
        const double offset = tolerance * i / (count / 2);
        result.push_back(centre - offset);
        result.push_back(centre + offset);
    }
    return result;
}

/** Account for total travel, including the contiguous approach. Use the
 * original inverse-velocity scaling with the URDF joint limits.
 */
double displacement(const urdf::ModelInterface &robot, const geo::Chain &chain, const Joints &seed, const std::vector<Joints> &path)
{
    Joints previous = seed, travelled = Joints::Zero();
    for (const auto &p : path) {
        travelled += (p - previous).cwiseAbs();
        previous = p;
    }
    Joints inverse_velocity;
    for (int i = 0; i < 7; ++i) { inverse_velocity[i] = 1. / robot.getJoint(chain.names()[i])->limits->velocity; }
    return (travelled.cwiseProduct(inverse_velocity) / inverse_velocity.sum()).squaredNorm();
}
} // namespace

Outcome solve(right_arm::Scene &scene, const YAML::Node &policy, const YAML::Node &runtime,
              const Snapshot &state, const YAML::Node &obstacles, const std::string &side,
              const MoveArm::Goal &goal, const std::function<void()> &check)
{
    const geo::Chain chain(scene.robot(), side + "_tool0", side + "_base_link");
    Joints current;
    for (int i = 0; i < 7; ++i) { current[i] = state.at(chain.names()[i]); }
    YAML::Node req;
    req["arm"] = side;
    req["joints"] = state;
    req["obstacles"] = obstacles;
    const auto motion = runtime["motion"];
    const double velocity = goal.velocity_scale > 0. ? goal.velocity_scale : motion["velocity_scale"].as<double>();
    const double acceleration = goal.acceleration_scale > 0. ? goal.acceleration_scale : motion["acceleration_scale"].as<double>();
    if (!std::isfinite(goal.velocity_scale) || !std::isfinite(goal.acceleration_scale) ||
        goal.velocity_scale < 0. || goal.acceleration_scale < 0. || velocity > 1. || acceleration > 1.) {
        throw std::invalid_argument("速度或加速度比例无效。");
    }
    req["velocity_scale"] = velocity;
    req["acceleration_scale"] = acceleration;
    Outcome out;
    if (goal.goal_type == MoveArm::Goal::GOAL_NAMED_STATE) {
        if (goal.named_state != "initial") { throw std::invalid_argument("未知命名姿态。"); }
        req["mode"] = "initial";
    } else if (goal.goal_type == MoveArm::Goal::GOAL_JOINT_POSITIONS) {
        if (goal.joint_names.size() != 7 || goal.joint_targets_rad.size() != 7) {
            throw std::invalid_argument("需要完整的七轴目标。");
        }
        std::map<std::string, double> ordered;
        for (int i = 0; i < 7; ++i) { ordered.emplace(goal.joint_names[i], goal.joint_targets_rad[i]); }
        std::vector<double> q;
        for (const auto &name : chain.names()) { q.push_back(ordered.at(name)); }
        req["mode"] = "joint";
        req["target"] = q;
    } else if (goal.goal_type == MoveArm::Goal::GOAL_POSE || goal.goal_type == MoveArm::Goal::GOAL_COMPUTE_IK) {
        set_pose(req, transform(goal.target_pose.pose, goal.position_only));
        req["position_only"] = goal.position_only;
        if (goal.goal_position_tolerance_m > 0.) { req["position_tolerance"] = goal.goal_position_tolerance_m; }
        if (goal.goal_orientation_tolerance_rad > 0.) { req["orientation_tolerance"] = goal.goal_orientation_tolerance_rad; }
    }

    const auto ordinary_plan = goal.goal_type <= MoveArm::Goal::GOAL_POSE;
    if (ordinary_plan) {
        out.path = right_arm::plan(scene, policy, req, {}, check);
        out.result.success = true;
        out.result.trajectory_point_count = out.path->samples.size();
        out.result.message = "规划完成，等待执行。";
        return out;
    }

    scene.set_obstacles(obstacles);
    auto snapshot = state;
    const auto valid = [&](const Joints &q, unsigned contact, std::string *why = nullptr) {
        check();
        for (int i = 0; i < 7; ++i) { snapshot.at(chain.names()[i]) = q[i]; }
        return scene.valid(snapshot, why, contact);
    };
    geo::Options options;
    options.position_only = goal.position_only;
    options.position_tolerance = policy["position_threshold"].as<double>();
    options.orientation_tolerance = policy["orientation_threshold"].as<double>();
    if (goal.goal_position_tolerance_m > 0.) { options.position_tolerance = std::min(options.position_tolerance, goal.goal_position_tolerance_m); }
    if (goal.goal_orientation_tolerance_rad > 0.) { options.orientation_tolerance = std::min(options.orientation_tolerance, goal.goal_orientation_tolerance_rad); }
    options.iterations = policy["geometric_iterations"].as<int>();
    options.restarts = policy["geometric_restarts"].as<int>();
    options.timeout_s = goal.ik_timeout_s > 0. ? std::min(goal.ik_timeout_s, motion["ik_timeout_max_s"].as<double>()) :
        policy["pose_global_ik_timeout_s"].as<double>();
    const auto fill_ik = [&](const Joints &q) {
        out.result.joint_names.assign(chain.names().begin(), chain.names().end());
        out.result.joint_targets_rad = values(q);
        out.result.success = true;
        out.result.message = "已找到有效逆解。";
    };
    if (goal.goal_type == MoveArm::Goal::GOAL_COMPUTE_IK) {
        std::string why;
        options.accept = [&](const Joints &q) { return valid(q, 0, &why); };
        const auto result = chain.solve(transform(goal.target_pose.pose, goal.position_only), current, options);
        if (result.status != geo::Status::success) { throw std::runtime_error(why.empty() ? "IK search exhausted without a solution within its budget" : "IK candidates rejected: " + why); }
        fill_ik(result.joints);
        return out;
    }

    const bool live = goal.goal_type == MoveArm::Goal::GOAL_GRASP_IK;
    const auto grasp = runtime["grasp"];
    constexpr unsigned contact = 1u;
    const double rad = std::acos(-1.) / 180.;
    const double tolerance = goal.override_grasp_preferences ? goal.approach_tolerance_rad : grasp["tolerance_deg"].as<double>() * rad;
    const double weight = goal.override_grasp_preferences ? goal.minimal_displacement_weight : .01;
    if (!std::isfinite(weight) || weight < 0. || (goal.grasp_axis_sign < -1 || goal.grasp_axis_sign > 1)) {
        throw std::invalid_argument("抓取权重或方向无效。");
    }
    options.reference_weight = weight;
    options.position_only = false;
    options.timeout_s = live ? std::min(options.timeout_s, grasp["live_ik_timeout_s"].as<double>()) :
        grasp["global_ik_timeout_s"].as<double>();
    auto [shoulder, plane] = chain.shoulder_plane(current);
    if (goal.lock_grasp_reference) {
        shoulder = Eigen::Vector3d(goal.grasp_shoulder.x, goal.grasp_shoulder.y, goal.grasp_shoulder.z);
        plane = Eigen::Vector3d(goal.grasp_plane_normal.x, goal.grasp_plane_normal.y, goal.grasp_plane_normal.z);
    }
    const auto &object = goal.target_pose.pose;
    const auto geometry = runtime["geometry"];
    const auto angles = pitches(goal.approach_pitch_rad, tolerance, grasp["angle_samples"].as<int>());
    const auto deadline = Clock::now() + std::chrono::duration<double>(grasp[live ? "live_search_time_s" : "search_time_s"].as<double>());
    const auto budget = [&]() {
        check();
        if (Clock::now() >= deadline) { throw std::runtime_error("抓取规划达到时间预算。"); }
    };
    const double minimum = live ? 0. : goal.pregrasp_min_m;
    const double maximum = live || goal.fixed_pregrasp ? minimum : goal.pregrasp_max_m;
    if (!std::isfinite(minimum) || !std::isfinite(maximum) || minimum < 0. || maximum < minimum ||
        maximum > motion["pregrasp_max_m"].as<double>()) { throw std::invalid_argument("预抓取距离无效。"); }
    std::string last_failure;
    for (double distance = minimum;; distance = std::min(maximum, distance + grasp["distance_step_m"].as<double>())) {
        for (const double pitch : angles) {
            budget();
            auto candidates = build_grasps(object, pitch, shoulder, plane,
                geometry["norm_epsilon"].as<double>(), geometry["approach_min_norm"].as<double>());
            struct Candidate { std::vector<Joints> path; int sign; double score; };
            std::vector<Candidate> viable;
            for (const auto &candidate : candidates) {
                if (goal.grasp_axis_sign != 0 && goal.grasp_axis_sign != candidate.sign) { continue; }
                budget();
                auto target = transform(candidate.pose);
                auto pre = target;
                pre.translation() -= distance * candidate.approach;
                auto pre_options = options;
                pre_options.accept = [&](const Joints &q) { return valid(q, live ? contact : 0); };
                const auto solved = chain.solve(pre, current, pre_options);
                if (solved.status != geo::Status::success) { continue; }
                std::vector<Joints> approach{solved.joints};
                if (!live) {
                    const auto count = std::max(1, static_cast<int>(std::ceil(distance / grasp["cartesian_step_m"].as<double>())));
                    auto local = options;
                    local.restarts = 1;
                    local.refine_seed_only = true;
                    local.timeout_s = grasp["local_ik_timeout_s"].as<double>();
                    local.position_tolerance = grasp["cartesian_ik"]["position_threshold_m"].as<double>();
                    local.orientation_tolerance = grasp["cartesian_ik"]["orientation_threshold_rad"].as<double>();
                    local.accept = [&](const Joints &q) {
                        return (q - approach.back()).cwiseAbs().maxCoeff() <= runtime["follow"]["continuity_rad"].as<double>() &&
                               valid(q, contact);
                    };
                    for (int i = 1; i <= count; ++i) {
                        budget();
                        auto point = target;
                        point.translation() -= (1. - static_cast<double>(i) / count) * distance * candidate.approach;
                        const auto step = chain.solve(point, approach.back(), local);
                        if (step.status != geo::Status::success) { break; }
                        approach.push_back(step.joints);
                    }
                    if (approach.size() != static_cast<std::size_t>(count + 1)) { continue; }
                }
                const double score = displacement(scene.robot(), chain, current, approach);
                viable.push_back({std::move(approach), candidate.sign, score});
            }
            std::sort(viable.begin(), viable.end(), [](const auto &a, const auto &b) { return a.score < b.score; });
            for (const auto &candidate : viable) {
                if (live) { fill_ik(candidate.path.back()); }
                else {
                    req["mode"] = "joint";
                    req["target"] = values(candidate.path.front());
                    try {
                        out.path = right_arm::plan(scene, policy, req, {}, budget);
                        out.result.pregrasp_point_count = out.path->samples.size();
                        right_arm::append_cartesian_approach(*out.path, scene, state, policy, side,
                            candidate.path, velocity, acceleration,
                            grasp["cartesian_translation_precision_m"].as<double>(),
                            grasp["cartesian_rotation_precision_rad"].as<double>(), budget);
                    } catch (const std::exception &e) {
                        check();
                        out.path.reset();
                        last_failure = e.what();
                        continue;
                    }
                    out.result.trajectory_point_count = out.path->samples.size();
                    out.result.cartesian_fraction = 1.;
                    out.result.success = true;
                    out.result.message = "预抓取与直线接近规划完成，等待执行。";
                }
                out.result.grasp_axis_sign = candidate.sign;
                out.result.grasp_shoulder.set__x(shoulder.x()).set__y(shoulder.y()).set__z(shoulder.z());
                out.result.grasp_plane_normal.set__x(plane.x()).set__y(plane.y()).set__z(plane.z());
                out.result.pregrasp_distance_m = distance;
                out.result.chosen_approach_pitch_rad = pitch;
                out.result.displacement_cost = candidate.score * weight * weight;
                return out;
            }
        }
        if (distance >= maximum) { break; }
    }
    throw std::runtime_error("无可行抓取候选。" + last_failure);
}
} // namespace arm_v2_cat::panel
