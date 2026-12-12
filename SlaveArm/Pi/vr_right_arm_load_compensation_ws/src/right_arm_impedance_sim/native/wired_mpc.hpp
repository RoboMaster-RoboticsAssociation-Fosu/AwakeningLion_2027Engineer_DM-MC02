#pragma once
#include <Eigen/Core>
#include <memory>
#include <utility>
#include <vector>

namespace wired {
using V = Eigen::Matrix<double,7,1>;
using M = Eigen::Matrix<double,7,7>;
using S = Eigen::Matrix<double,6,1>;
using Mounts = std::vector<std::pair<Eigen::Vector3d,Eigen::Matrix3d>>;

// One checked reference stream and one prediction history per H7 selection.
class ProgressMpc {
public:
    ProgressMpc(const Mounts&, const M&, const V&, const V&, const V&, const V&, const V&, double);
    ~ProgressMpc();
    void set_tracking_weights(double stiffness_time_squared, double change_weight);
    V solve(double t, const V& q, const V& v, const V& rq, const V& rv, const S& k, const S& d,
            double kg, double observed, const V& measured, const V& oq, const V& ov, const V& applied,
            double delay, double path_rate_limit);
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
