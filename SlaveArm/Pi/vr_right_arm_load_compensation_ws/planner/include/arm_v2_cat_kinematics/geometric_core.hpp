#pragma once
#include <Eigen/Geometry>
#include <array>
#include <functional>
#include <string>
#include <utility>
#include <urdf_model/model.h>
#include <vector>
namespace arm_v2_cat::geometric
{
using Joints = Eigen::Matrix<double, 7, 1>;
/** One request: geometric tolerances, finite work budget, and optional candidate acceptance. */
struct Options
{
    bool position_only = false;
    // A measured continuation seed already has a valid posture; do not reselect it with CCD.
    bool refine_seed_only = false;
    double position_tolerance = 0.001, orientation_tolerance = 0.01;
    double timeout_s = 0.05, reference_weight = 0.01;
    int iterations = 80, restarts = 16;
    std::function<bool(const Joints &)> accept;
};
enum class Status
{
    success,
    exhausted,
    invalid_input,
    candidate_rejected
};
struct Result
{
    Status status = Status::exhausted;
    Joints joints = Joints::Zero();
    double position_error = 0.0, orientation_error = 0.0;
    int iterations = 0, candidates_rejected = 0;
};
/** Exact exported transforms; geometric one-axis minimization followed by bounded root refinement.
 * No ROS callbacks, scene fetch, random generator, velocity limit, or actuator output in the core.
 */
class Chain
{
  public:
    explicit Chain(const urdf::ModelInterface &model, const std::string &tip = "tool0",
                   const std::string &base = "");
    Eigen::Isometry3d forward(const Joints &q) const;
    /** Second joint's pivot and axis in the arm base, used for the grasp pitch plane. */
    std::pair<Eigen::Vector3d, Eigen::Vector3d> shoulder_plane(const Joints &q) const;
    Result solve(const Eigen::Isometry3d &target, const Joints &seed, const Options &options) const;
    /** Task-priority local posture search: exact FK/acceptance remains authoritative.
     * Initial posture is a secondary preference; the previous increment penalizes reversal.
     */
    Result coordinate(const Eigen::Isometry3d &target, const Joints &seed, const Joints &initial,
                      const Joints &previous_increment, const Options &options) const;
    const std::array<std::string, 7> &names() const
    {
        return names_;
    }
    const Joints &lower() const
    {
        return lower_;
    }
    const Joints &upper() const
    {
        return upper_;
    }

  private:
    std::array<Eigen::Isometry3d, 7> origins_;
    std::array<Eigen::Vector3d, 7> axes_;
    std::array<std::string, 7> names_;
    Joints lower_, upper_;
    std::array<bool, 7> continuous_{};
    Eigen::Isometry3d tool_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d frames(const Joints &q, std::array<Eigen::Vector3d, 7> &points,
                             std::array<Eigen::Vector3d, 7> &axes) const;
};
} // namespace arm_v2_cat::geometric
