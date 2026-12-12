#pragma once

#include <arm_v2_cat_kinematics/geometric_core.hpp>
#include <fcl/fcl.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <chrono>
#include <filesystem>
#include <map>
#include <limits>
#include <optional>
#include <set>

namespace right_arm
{
using Joints = arm_v2_cat::geometric::Joints;
using Snapshot = std::map<std::string, double>;
using Clock = std::chrono::steady_clock;

struct Sample
{
    double time;
    Joints position, velocity, acceleration;
};

struct Plan
{
    std::vector<Sample> samples;
    double ik_ms = 0, search_ms = 0, timing_ms = 0;
    double contact_from_s = std::numeric_limits<double>::infinity();
    std::size_t goals = 0, waypoints = 0, collision_checks = 0;
};

/** Frozen joint and obstacle snapshot. One Scene per planner thread. */
class Scene
{
public:
    explicit Scene(const std::filesystem::path &path);
    Snapshot initial() const;
    Snapshot snapshot(const YAML::Node &request) const;
    void set_obstacles(const YAML::Node &node);
    const urdf::ModelInterface &robot() const { return *model_; }
    void set_energy(const std::filesystem::path &mesh, const Eigen::Isometry3d &pose, double scale, std::optional<Eigen::Isometry3d> tool_offset = std::nullopt,
                    bool simulate_grasp = false);
    /** Actual intersections of each separate jaw with the stationary workpiece. */
    unsigned finger_contacts(const Snapshot &positions);
    void clear_energy() { energy_.reset(); tool_offset_.reset(); }
    bool valid(const Snapshot &positions, std::string *reason = nullptr, unsigned energy_contact = 0);
    /** Link transforms for visualization of a validated joint snapshot. */
    std::map<std::string, Eigen::Isometry3d> link_poses(const Snapshot &positions);
    std::size_t checks() const { return checks_; }

private:
    struct Link
    {
        std::string name;
        int parent;
        urdf::JointConstSharedPtr joint;
        Eigen::Isometry3d origin;
    };
    struct Body
    {
        std::size_t link;
        Eigen::Isometry3d origin;
        std::string name;
        fcl::CollisionObjectd object;
        unsigned energy_contact = 0;
    };

    bool update_frames(const Snapshot &positions, std::string *reason);
    void add_link(const urdf::LinkConstSharedPtr &link, int parent,
                  const std::filesystem::path &assets);
    std::shared_ptr<urdf::ModelInterface> model_;
    std::vector<Link> links_;
    std::vector<Body> bodies_, obstacles_;
    std::optional<fcl::CollisionObjectd> energy_;
    std::shared_ptr<fcl::CollisionGeometryd> energy_mesh_;
    std::filesystem::path energy_mesh_path_;
    std::optional<Eigen::Isometry3d> tool_offset_;
    bool simulate_grasp_ = false;
    std::size_t tool_index_ = 0;
    double energy_scale_ = 0.;
    std::vector<std::pair<std::size_t, std::size_t>> pairs_;
    std::vector<Eigen::Isometry3d> frames_;
    Snapshot initial_;
    std::size_t checks_ = 0;
};

Eigen::Isometry3d read_pose(const YAML::Node &node);
/** A host may provide scene validity from its synchronized FCL scene. The
 * command-line planner defaults to the independent URDF/SRDF FCL scene.
 */
using StateValidity = std::function<bool(const Snapshot &, std::string *)>;
Plan plan(Scene &scene, const YAML::Node &policy, const YAML::Node &request,
          const StateValidity &validity = {}, const std::function<void()> &check = {});
/** Time an already specified joint polyline in the same FCL snapshot and append it. */
void append_cartesian_approach(Plan &plan, Scene &scene, Snapshot snapshot, const YAML::Node &policy,
    const std::string &side, const std::vector<Joints> &path, double velocity_scale,
    double acceleration_scale, double position_tolerance, double orientation_tolerance,
    const std::function<void()> &check);

} // namespace right_arm
