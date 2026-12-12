#pragma once
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#ifndef ARM_CONFIG_PACKAGE
#error "Set ARM_CONFIG_PACKAGE to the package that owns the runtime configuration"
#endif

namespace arm_v2_cat
{
/** Read installed source configuration once. Missing or malformed values never get a code fallback. */
class Settings
{
public:
    explicit Settings(const std::string & file)
    : file_(file), values_(YAML::LoadFile(
        ament_index_cpp::get_package_share_directory(ARM_CONFIG_PACKAGE) + "/config/" + file))
    {
        if (!values_.IsMap()) { throw std::runtime_error("Invalid configuration root: " + file_); }
        if (file == "runtime.yaml") {
            for (const auto key : {
                "common.feedback_timeout_ms", "common.connection_timeout_ms", "common.poll_interval_ms",
                "common.service_timeout_ms", "common.wait_slice_ms", "motion.ready_timeout_ms",
                "motion.pose_planning_attempt_time_s", "motion.pose_live_search_time_s", "motion.pose_search_time_s",
                "motion.pose_local_ik_timeout_s", "motion.pose_global_ik_timeout_s",
                "motion.pose_ik_candidates", "motion.timing_epsilon",
                 "motion.trajectory_check_step_rad", "motion.goal_joint_tolerance_rad", "motion.planning_time_s", "motion.group_setup_timeout_s", "motion.state_timeout_s",
                "motion.execution_timeout_ms", "motion.endpoint_timeout_ms", "motion.mode_timeout_ms",
                "grasp.search_time_s", "grasp.live_search_time_s", "grasp.distance_step_m",
                "grasp.cartesian_step_m", "grasp.cartesian_rotation_step_rad", "grasp.pregrasp_planning_time_s", "grasp.live_ik_timeout_s",
                "grasp.time_resample_s", "grasp.local_ik_timeout_s", "grasp.global_ik_timeout_s",
                "grasp.cartesian_translation_precision_m", "grasp.cartesian_rotation_precision_rad",
                "grasp.cartesian_max_resolution", "direct.heartbeat_ms", "direct.servo_ms",
                "direct.controller_poll_ms", "direct.controller_timeout_ms", "direct.list_timeout_ms",
                "direct.collision_timeout_ms", "direct.switch_timeout_ms", "direct.switch_watchdog_ms",
                "rings.update_ms", "gui.ros_pump_ms", "gui.status_update_ms", "gui.live_update_ms",
                "gui.slider_units_per_rad", "gui.pose_import_max_bytes", "gui.weight_max",
                "geometry.norm_epsilon", "geometry.approach_min_norm"}) {
                if (get<double>(key) <= 0.0) { throw std::runtime_error(file_ + ": positive value required: " + key); }
            }
            if (get<double>("motion.timing_max_stretch") < 1.0 ||
                get<std::string>("motion.primary_planner").empty()) {
                throw std::runtime_error(file_ + ": invalid planner/timing settings");
            }
            const auto count = get<int>("grasp.angle_samples");
            if (count < 3 || count % 2 != 1 || get<int>("grasp.ik_attempts_per_angle") < 1) {
                throw std::runtime_error(file_ + ": invalid grasp sample/attempt counts");
            }
            if (get<int>("motion.pose_ik_candidates") < 1 ||
                get<double>("grasp.cartesian_max_resolution") > 1.0 ||
                get<double>("grasp.cartesian_ik.timeout_s") < 0.0) {
                throw std::runtime_error(file_ + ": invalid IK attempts/precision settings");
            }
            if (get<double>("energy.mesh_scale") <= 0.0 || get<std::string>("energy.mesh_resource").empty()) {
                throw std::runtime_error(file_ + ": positive mesh scale and energy mesh resource required");
            }
            for (const auto key : {"motion.velocity_scale", "motion.acceleration_scale"}) {
                if (get<double>(key) <= 0.0 || get<double>(key) > 1.0) {
                    throw std::runtime_error(file_ + ": scale must be in (0,1]: " + key);
                }
            }
            if (get<double>("grasp.tolerance_deg") < 0.0 ||
                get<double>("grasp.tolerance_deg") > get<double>("gui.tolerance_limit_deg")) {
                throw std::runtime_error(file_ + ": default approach tolerance is out of range");
            }
        }
    }
    /** Traverse a dotted key and validate numeric inputs before they reach control or Qt. */
    template<class T> T get(const std::string & key) const
    {
        try {
            YAML::Node value = values_;
            std::size_t start = 0;
            do {
                const auto end = key.find('.', start);
                const YAML::Node parent = value;
                value.reset(lookup(parent, key.substr(start, end - start)));
                if (end == std::string::npos) { break; }
                start = end + 1;
            } while (start < key.size());
            if (!value.IsDefined()) { throw std::runtime_error("missing key"); }
            const auto result = value.as<T>();
            if constexpr (std::is_floating_point_v<T>) {
                if (!std::isfinite(result)) { throw std::runtime_error("non-finite number"); }
            } else if constexpr (std::is_same_v<T, std::vector<double>>) {
                for (const auto number : result) {
                    if (!std::isfinite(number)) { throw std::runtime_error("non-finite array"); }
                }
            }
            return result;
        } catch (const std::exception & error) {
            throw std::runtime_error(file_ + ": " + key + ": " + error.what());
        }
    }
private:
    /** yaml-cpp preserves merge aliases but does not resolve << keys; explicit values win. */
    static YAML::Node lookup(const YAML::Node & parent, const std::string & key)
    {
        if (!parent.IsMap()) { throw std::runtime_error("configuration path is not a map"); }
        const auto own = parent[key];
        if (own.IsDefined()) { return own; }
        const auto merged = parent["<<"];
        if (!merged.IsDefined()) { return YAML::Node(YAML::NodeType::Undefined); }
        if (merged.IsMap()) { return lookup(merged, key); }
        if (merged.IsSequence()) {
            for (const auto & inherited : merged) {
                const auto value = lookup(inherited, key);
                if (value.IsDefined()) { return value; }
            }
        }
        return YAML::Node(YAML::NodeType::Undefined);
    }
    std::string file_;
    YAML::Node values_;
};
}
