#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <functional>
#include <optional>

namespace right_arm::load {

using Joint = Eigen::Matrix<double, 7, 1>;
using Wrench = Eigen::Matrix<double, 6, 1>;
using Jacobian = Eigen::Matrix<double, 6, 7>;
using Angles = Eigen::Matrix<double, 9, 1>;

struct Feedback {
    double stamp_s;
    Joint position, speed, accepted, sent, support, base;
    std::optional<std::uint32_t> receipt;
};

struct Tuning {
    Joint peak, continuous, low, high;
    Wrench integral_gain;
    double return_damping;
    double search_period, smoothing, posture_speed, demand_scale, search_step, distance_cost;
};

struct Pose {
    Eigen::Vector3d position;
    Eigen::Quaterniond rotation;
    Jacobian jacobian;
};

Pose forward(const Joint& q);
Joint gravity(const Joint& q);

class LoadControl {
public:
    explicit LoadControl(const Tuning& tuning);
    void reset();
    Joint step(const Feedback& feedback, const Joint& reference, const Joint& speed,
               const Wrench& stiffness, const Wrench& damping);
    const Wrench& bias() const;
    const Wrench& wrench() const;
    unsigned qp_solves() const;

private:
    Tuning tuning_;
    Wrench bias_ = Wrench::Zero();
    Wrench wrench_ = Wrench::Zero();
    std::optional<double> stamp_;
    std::optional<std::uint32_t> receipt_;
    unsigned solves_ = 0;
};

struct PostureResult {
    Joint reference, velocity;
    double nominal_capacity, capacity;
    bool searched;
};

using CollisionCheck = std::function<bool(const Angles&, const Angles&)>;

class RedundantPosture {
public:
    explicit RedundantPosture(const Tuning& tuning);
    void reset();
    PostureResult step(double stamp, double dt, const Joint& reference, const Wrench& correction,
                       double payload, const Eigen::Vector3d& com, const Eigen::Vector2d& fingers,
                       const CollisionCheck& clear = {});

private:
    Tuning tuning_;
    std::optional<Joint> seed_;
    std::optional<Joint> target_;
    double next_search_ = 0.;
};

}  // namespace right_arm::load
