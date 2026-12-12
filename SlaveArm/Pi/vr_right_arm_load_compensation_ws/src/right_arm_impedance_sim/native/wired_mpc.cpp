// Port of the calibrated receding-horizon solver; checked knots and times use the H7 clock.
#include "wired_mpc.hpp"
#include "joint_speed_limit.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>
#include "arm_dynamics_compensation.h"

namespace wired {
using V = Eigen::Matrix<double, 7, 1>;
using M = Eigen::Matrix<double, 7, 7>;
using Task = Eigen::Matrix<double, 6, 1>;
using J = Eigen::Matrix<double, 6, 7>;
using Mounts = std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>>;
constexpr int stages = 8, knots = 3, variables = 7 * knots;
constexpr double h = .020;
using Input = Eigen::Matrix<double, variables, 1>;
using Hessian = Eigen::Matrix<double, variables, variables>;
using Sens = Eigen::Matrix<double, 7, variables>;
struct State {
    V q, v;
};
struct Model {
    M mass;
    V support, disturbance;
    M gravity_slope;
    V origin, friction_scale, viscous;
};
struct Stage {
    State x;
    Sens q, v;
};
using Rollout = std::array<Stage, stages>;
struct TimedCommand {
    double at;
    V tau;
};

// Local differential kinematics preserve the seven-axis geometry and true TCP offset.
class Geometry {
    Mounts chain;

public:
    explicit Geometry(Mounts c) : chain(std::move(c)) {
        if (chain.size() != 8) throw std::invalid_argument("seven joints and TCP required");
    }
    J jacobian(const V& q) const {
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
        J j;
        for (int i = 0; i < 7; ++i) {
            p += r * chain[i].first;
            r *= chain[i].second;
            j.col(i).head<3>() = p;
            j.col(i).tail<3>() = r.col(2);
            r *= Eigen::AngleAxisd(q[i], Eigen::Vector3d::UnitZ()).toRotationMatrix();
        }
        p += r * chain.back().first;
        for (int i = 0; i < 7; ++i)
            j.col(i).head<3>() = j.col(i).tail<3>().cross(p - j.col(i).head<3>());
        return j;
    }
    V gravity(const V& q, double kg) const {
        auto f = q.cast<float>().eval();
        Eigen::Matrix<float, 7, 1> out;
        if (!ArmGravityCompensation_CalculateFitted(f.data(), out.data()))
            throw std::invalid_argument("gravity input");
        V g = out.cast<double>();
        if (kg > 0.) g += kg * 9.80665 * jacobian(q).row(2).transpose();
        return g;
    }
};

static V friction(const V& v) {
    auto f = v.cast<float>().eval();
    Eigen::Matrix<float, 7, 1> out;
    ArmDynamics_Friction(f.data(), out.data());
    return out.cast<double>();
}
static V difference(const V& a, const V& b) {
    V x = a - b;
    x[6] = std::remainder(x[6], 2. * std::acos(-1.));
    return x;
}

class Controller {
    Geometry geometry;
    M inertia;
    V loss, low, high, cap, rise, speed;
    bool adaptive;
    double velocity_from_stiffness = .0016;
    double effort_change_weight = 1.;
    std::vector<double> times;
    std::vector<V> positions;
    double start = 0., last_stamp = -1., last_diag = -1., last_wall = -1.;
    double progress = 0., rate = 1.;
    Input previous_plan = Input::Zero();
    V last_tau = V::Zero(), load = V::Zero(), preload = V::Zero();
    std::deque<TimedCommand> commands;
    V motion_mix = V::Constant(.22), covariance = V::Zero(), variance = V::Zero();
    V avg_x = V::Zero(), avg_y = V::Zero(), mean_force = V::Zero(), mean_drag = V::Zero(),
      mean_vel = V::Zero();
    V sample_v = V::Zero(), joint_load = V::Zero();
    double block_start = -1.;
    std::deque<std::pair<double, V>> encoder;
    // Combine encoder displacement and reported speed over the same interval.
    // Near rest displacement is informative even when drive velocity is quantized.
    V velocity(double stamp, const V& q, const V& v) {
        encoder.emplace_back(stamp, q);
        while (encoder.size() > 2 && encoder[1].first <= stamp - .024) encoder.pop_front();
        const double age = stamp - encoder.front().first;
        if (age < .004) return V::Zero();
        V displacement = difference(q, encoder.front().second) / age;
        V weight =
            (displacement.cwiseAbs().array() / (displacement.cwiseAbs().array() + .025)).matrix();
        return displacement + weight.cwiseProduct(v - displacement);
    }

    // Piecewise-linear geometry stays on the sampled segment. Derivatives use
    // the logged tangents (no numerical differentiation of uneven packet stamps).
    std::vector<V> tangents;
    State reference(double s) const {
        if (s <= times.front()) return {positions.front(), V::Zero()};
        if (s >= times.back()) return {positions.back(), V::Zero()};
        const auto n = std::upper_bound(times.begin(), times.end(), s) - times.begin();
        const double f = (s - times[n - 1]) / (times[n] - times[n - 1]);
        return {positions[n - 1] + f * (positions[n] - positions[n - 1]),
                (1. - f) * tangents[n - 1] + f * tangents[n]};
    }
    static std::array<double, knots> weights(double s) {
        // First command, then two independent future knots at 80 and 160 ms.
        double a = std::clamp((s - h) / (.08 - h), 0., 1.), b = std::clamp((s - .08) / .08, 0., 1.);
        return {1. - a, a - b, b};
    }
    static V sample(const Input& u, const std::array<double, knots>& w) {
        V tau = V::Zero();
        for (int i = 0; i < knots; ++i) tau += w[i] * u.segment<7>(7 * i);
        return tau;
    }
    Input project(Input u, double dt) const {
        V prev = last_tau;
        const double intervals[knots] = {dt, .08 - h, .08};
        for (int i = 0; i < knots; ++i) {
            V bound = rise * intervals[i];
            prev = u.segment<7>(7 * i)
                       .cwiseMax(prev - bound)
                       .cwiseMin(prev + bound)
                       .cwiseMax(-cap)
                       .cwiseMin(cap);
            u.segment<7>(7 * i) = prev;
        }
        return u;
    }
    // Linearly implicit friction avoids integrating the high slope at reversal explicitly.
    M advance(State& x, const V& tau, const Model& m, double dt, M* velocity_map = nullptr) const {
        const V f = m.friction_scale.cwiseProduct(friction(x.v));
        const V slope = m.friction_scale.cwiseProduct(
                            (friction(x.v + V::Constant(.001)) - friction(x.v - V::Constant(.001)))
                                .cwiseMax(0.)) /
                            .002 +
                        m.viscous;
        M system = m.mass;
        system.diagonal() += dt * slope;
        const M b = system.ldlt().solve(dt * M::Identity());
        if (velocity_map) *velocity_map = M::Identity() - b * slope.asDiagonal();
        x.v += b * (tau - m.support - m.gravity_slope * (x.q - m.origin) - f -
                    m.viscous.cwiseProduct(x.v) + m.disturbance);
        x.q += dt * x.v;
        return b;
    }
    Rollout simulate(State x, const Input& u, const Model& m, bool derivatives) const {
        Rollout out{};
        Sens sq = Sens::Zero(), sv = Sens::Zero();
        for (int i = 0; i < stages; ++i) {
            const auto w = weights((i + 1) * h);
            M av;
            M bu = advance(x, sample(u, w), m, h, derivatives ? &av : nullptr);
            if (derivatives) {
                sv = (av * sv - bu * m.gravity_slope * sq).eval();
                for (int j = 0; j < knots; ++j) sv.middleCols<7>(7 * j) += bu * w[j];
                sq += h * sv;
                out[i].q = sq;
                out[i].v = sv;
            }
            if (!derivatives) {
                out[i].q.setZero();
                out[i].v.setZero();
            }
            out[i].x = x;
        }
        return out;
    }
    // Score tracking and terminal rest, predicted speed and travel violations,
    // effort and changes of effort. Each candidate is rescored with nonlinear friction.
    double objective(const Rollout& rollout, const std::array<State, stages>& target, const M& k,
                     const M& d, const Input& u, const Input& ff, const Hessian& penalty,
                     const Hessian& magnitude, bool path_active) const {
        double cost = (u - ff).dot(magnitude * (u - ff));
        Input repeated;
        for (int i = 0; i < knots; ++i) repeated.segment<7>(7 * i) = last_tau;
        cost += (u - repeated).dot(penalty * (u - repeated));
        for (int i = 0; i < stages; ++i) {
            const State& x = rollout[i].x;
            V e = difference(x.q, target[i].q), v = x.v - target[i].v;
            V travel = (low - x.q).cwiseMax(0.) + (x.q - high).cwiseMax(0.);
            V fast = (x.v.cwiseAbs() - speed).cwiseMax(0.);
            cost += (i == stages - 1 ? 3. : 1.) * (e.dot(k * e) + v.dot(d * v));
            cost += 40000. * travel.squaredNorm() + 25. * fast.squaredNorm();
            if (path_active) cost += 1.8 * x.v.cwiseQuotient(speed).array().pow(4).sum();
        }
        return cost;
    }

public:
    V estimated_load() const { return load; }
    double horizon, selected_rate = 1., phase = 0.;
    double path_rate_limit = 2.;  // Interactive speed governor, in units of nominal path speed.
    Input plan = Input::Zero();
    Controller(Mounts mounts, M mass, V damping, V lower, V upper, V peak, V rates, double delay,
               bool variable)
        : geometry(std::move(mounts)),
          inertia(mass),
          loss(damping),
          low(lower),
          high(upper),
          cap(peak),
          rise(rates),
          adaptive(variable),
          horizon(delay) {
        speed = V::Constant(right_arm_impedance::joint_speed_limit_rad_s);
        if (!mass.allFinite() || !mass.isApprox(mass.transpose()) ||
            mass.llt().info() != Eigen::Success || !damping.allFinite() ||
            (damping.array() < 0.).any() || lower.hasNaN() || upper.hasNaN() ||
            (lower.array() >= upper.array()).any() || !peak.allFinite() ||
            (peak.array() <= 0.).any() || !rates.allFinite() || (rates.array() <= 0.).any())
            throw std::invalid_argument("invalid motor model");
    }
    // Offline calibration of the velocity-error and torque-difference costs.
    // Defaults reproduce the published baseline; actuator and path limits are independent.
    void set_tracking_weights(double stiffness_time_squared, double change_weight) {
        if (!std::isfinite(stiffness_time_squared) || stiffness_time_squared < 0. ||
            !std::isfinite(change_weight) || change_weight <= 0.)
            throw std::invalid_argument("invalid tracking weights");
        velocity_from_stiffness = stiffness_time_squared;
        effort_change_weight = change_weight;
    }
    void set_path(const std::vector<double>& at, const std::vector<V>& q, const std::vector<V>& v,
                  double accepted) {
        if (at.size() < 2 || at.size() != q.size() || q.size() != v.size() ||
            !std::isfinite(accepted))
            throw std::invalid_argument("path shape");
        for (size_t i = 0; i < at.size(); ++i)
            if (!std::isfinite(at[i]) || at[i] < 0. || (i && at[i] <= at[i - 1]) ||
                !q[i].allFinite() || !v[i].allFinite())
                throw std::invalid_argument("invalid path knot");
        times = at;
        positions = q;
        tangents = v;
        start = accepted;
        progress = 0.;
        rate = 1.;
        last_wall = -1.;
    }
    // RViz contributes collision-checked knots as the operator drags the handle.
    // Retain phase and the previous torque plan when extending the same motion.
    void append_path_point(double at, const V& q, const V& v) {
        if (times.empty() || !std::isfinite(at) || at <= times.back() ||
            !q.allFinite() || !v.allFinite())
            throw std::invalid_argument("invalid streamed path knot");
        if (times.size() >= 256 && times[128] < progress) {
            times.erase(times.begin(), times.begin() + 128);
            positions.erase(positions.begin(), positions.begin() + 128);
            tangents.erase(tangents.begin(), tangents.begin() + 128);
        }
        times.push_back(at);
        positions.push_back(q);
        tangents.push_back(v);
    }
    // Cancel the reference trajectory without discarding motor and observer history.
    void clear_path() {
        times.clear();
        positions.clear();
        tangents.clear();
        last_wall = -1.;
        progress = phase = 0.;
        rate = selected_rate = 1.;
    }
    V step(double t, const V& q, const V& v, const V& rq, const V& rv, const Task& stiff,
           const Task& damper, double kg, double obs, const V& measured, const V& oq, const V& ov,
           const V& applied) {
        const double dt = last_stamp < 0. ? .01 : t - last_stamp;
        if (!std::isfinite(t + kg + obs + horizon) || t < 0. || kg < 0. || obs > t + 1.e-7 ||
            horizon < 0. || horizon > .15000001 || dt <= 0. || dt > .15000001 || !q.allFinite() ||
            !v.allFinite() || !rq.allFinite() || !rv.allFinite() || !measured.allFinite() ||
            !applied.allFinite() || !oq.allFinite() || !ov.allFinite() || !stiff.allFinite() ||
            !damper.allFinite() || (stiff.array() < 0.).any() || (damper.array() < 0.).any())
            throw std::invalid_argument("invalid feedback or model time");
        const bool first = last_stamp < 0.;
        last_stamp = t;
        const J j = geometry.jacobian(q);
        Model model{inertia + kg * j.topRows<3>().transpose() * j.topRows<3>(),
                    geometry.gravity(q, kg),
                    V::Zero(),
                    M::Zero(),
                    q,
                    V::Ones(),
                    loss};
        const V sensed = velocity(t, q, v);
        if (first) {
            preload = applied - model.support;
            last_tau = applied;
            for (int i = 0; i < knots; ++i) previous_plan.segment<7>(7 * i) = applied;
        }
        model.support += preload;
        for (int i = 0; i < 7; ++i) {
            V delta = q;
            delta[i] += .001;
            model.gravity_slope.col(i) =
                (geometry.gravity(delta, kg) + preload - model.support) / .001;
        }
        // Identify between plausible low- and nominal-inertia dynamics from integrated
        // feedback only. A slowly varying external force is an unknown intercept.
        const V extra_viscous = (V() << 2.5, 3.5, .8, 2.2, .12, .12, .14).finished();
        const V light_viscous = loss + extra_viscous;
        const M payload = model.mass - inertia;
        if (obs > last_diag) {
            if (block_start < 0.) {
                block_start = obs;
                sample_v = sensed;
            }
            double span = obs - block_start;
            if (last_diag >= 0.) {
                double delta = obs - last_diag;
                mean_force += delta * (measured - geometry.gravity(oq, kg) - preload);
                mean_drag += delta * friction(ov);
                mean_vel += delta * ov;
            }
            if (span >= .039) {
                const V accel = (sensed - sample_v) / span;
                const V base = inertia * accel, drag = mean_drag / span, vel = mean_vel / span;
                const V lean = .10 * base + .30 * drag + light_viscous.cwiseProduct(vel);
                const V x = base + drag + loss.cwiseProduct(vel) - lean;
                const V y = mean_force / span - payload * accel - lean;
                V ex = x - avg_x, ey = y - avg_y;
                const double a = -std::expm1(-span / .6), b = -std::expm1(-span / .25);
                avg_x += b * ex;
                avg_y += b * ey;
                covariance += a * (ex.cwiseProduct(ey) - covariance);
                variance += a * (ex.cwiseProduct(ex) - variance);
                const V prior = (.0012 * rise).cwiseAbs2();
                motion_mix = (covariance + .22 * prior)
                                 .cwiseQuotient(variance + prior)
                                 .cwiseMax(0.)
                                 .cwiseMin(1.);
                joint_load +=
                    (-std::expm1(-span / .16)) * (motion_mix.cwiseProduct(x) - y - joint_load);
                mean_force.setZero();
                mean_drag.setZero();
                mean_vel.setZero();
                sample_v = sensed;
                block_start = obs;
            }
            last_diag = obs;
        }
        model.mass = payload;
        model.mass.diagonal() +=
            (V::Constant(.10) + .90 * motion_mix).cwiseProduct(inertia.diagonal());
        model.friction_scale = V::Constant(.30) + .70 * motion_mix;
        model.viscous = light_viscous + motion_mix.cwiseProduct(loss - light_viscous);
        model.disturbance = load = joint_load;
        if (first) {
            plan = previous_plan;
            commands.push_back({t, applied});
            return applied;
        }
        // Roll forward only commands already emitted, starting from observed drive torque.
        State initial{q, sensed};
        V motor = applied;
        while (commands.size() > 1 && commands[1].at <= obs) commands.pop_front();
        size_t n = 0;
        for (double now = obs; now < t + horizon - 1.e-8;) {
            while (n + 1 < commands.size() && commands[n + 1].at <= now + 1.e-9) ++n;
            double h0 = std::min(.006, t + horizon - now);
            if (now < t - 1.e-8) h0 = std::min(h0, t - now);
            V change = commands[n].tau - motor;
            motor += change.cwiseMax(-rise * h0).cwiseMin(rise * h0);
            if (now >= t - 1.e-8) advance(initial, motor, model, h0);
            now += h0;
        }
        if (!std::isfinite(path_rate_limit) || path_rate_limit < 0. || path_rate_limit > 2.)
            throw std::invalid_argument("invalid path speed ceiling");
        if (adaptive) rate = std::min(rate, path_rate_limit);
        const bool moving = !times.empty() && t >= start && progress < times.back();
        const double wall = t;
        if (!times.empty() && wall >= start) {
            if (adaptive) {
                double elapsed = last_wall < 0. ? wall - start : wall - last_wall;
                progress = std::min(times.back(), progress + std::max(0., elapsed) * rate);
            } else
                progress = std::min(times.back(), wall - start);
            last_wall = wall;
        }
        const M k = j.transpose() * stiff.asDiagonal() * j + 4. * M::Identity();
        const M d = velocity_from_stiffness * k + .003 * j.transpose() * damper.asDiagonal() * j + .035 * model.mass;
        const V offset =
            k.ldlt().solve(load);  // desired static compliance given estimated external load
        Input nominal;
        for (int i = 0; i < knots; ++i)
            nominal.segment<7>(i * 7) = sample(previous_plan, weights((i == 0   ? h
                                                                       : i == 1 ? .08
                                                                                : .16) +
                                                                      dt));
        nominal = project(nominal, dt);
        const Rollout shadow = simulate(initial, nominal, model, true);

        Hessian mag = Hessian::Zero(), smooth = Hessian::Zero();
        const V resistance = (k.diagonal().cwiseMax(5.)).cwiseInverse();
        for (int i = 0; i < knots; ++i) {
            const M price = (1.6 * resistance).asDiagonal();
            mag.block<7, 7>(i * 7, i * 7) = price;
            const M drag = ((i == 0 ? 1.8 : .5) * effort_change_weight * resistance).asDiagonal();
            smooth.block<7, 7>(i * 7, i * 7) += drag;
            if (i) {
                smooth.block<7, 7>((i - 1) * 7, (i - 1) * 7) += drag;
                smooth.block<7, 7>(i * 7, (i - 1) * 7) -= drag;
                smooth.block<7, 7>((i - 1) * 7, i * 7) -= drag;
            }
        }
        Hessian hessian = mag + smooth;
        Input repeated;
        for (int i = 0; i < knots; ++i) repeated.segment<7>(7 * i) = last_tau;
        // Quartic speed cost preserves reserve for an unknown external push. It varies
        // continuously across the entire path, with curvature included in the torque solve.
        const bool path_active = !times.empty() && t >= start;
        Input reserve_gradient = Input::Zero();
        for (int i = 0; i < stages; ++i) {
            const auto& s = shadow[i];
            if (path_active) {
                const V normalized = s.x.v.cwiseQuotient(speed);
                const V slope = (3.6 * normalized.array().cube() / speed.array()).matrix();
                const V curvature =
                    (10.8 * normalized.array().square() / speed.array().square()).matrix();
                reserve_gradient.noalias() += s.v.transpose() * slope;
                hessian.noalias() += s.v.transpose() * curvature.asDiagonal() * s.v;
            }
            double w = i == stages - 1 ? 3. : 1.;
            hessian.noalias() += w * (s.q.transpose() * k * s.q + s.v.transpose() * d * s.v);
        }
        const auto decomposition = hessian.ldlt();
        double best = std::numeric_limits<double>::infinity(), winning = 1.;
        const bool choose = adaptive && moving;
        const std::array<double, 3> speeds = {std::min(rate, std::max(.35, rate - 6. * dt)), rate,
                                              std::min(path_rate_limit, rate + 6. * dt)};
        for (int branch = 0; branch < (choose ? 3 : 1); ++branch) {
            const double pace = choose ? speeds[branch] : 1.;
            std::array<State, stages> targets;
            Input ff;
            for (int i = 0; i < stages; ++i) {
                double lead = horizon + (i + 1) * h;
                State ref = !times.empty() && t >= start ? reference(progress + pace * lead)
                                                         : State{rq, rv};
                ref.v *= pace;
                ref.q += offset;
                targets[i] = ref;
                if (i == 0 || i == 3 || i == 7) {
                    int col = i == 0 ? 0 : i == 3 ? 1 : 2;
                    ff.segment<7>(7 * col) = model.support + model.gravity_slope * (ref.q - q) +
                                             model.friction_scale.cwiseProduct(friction(ref.v)) +
                                             model.viscous.cwiseProduct(ref.v);
                }
            }
            Input gradient =
                reserve_gradient + mag * (nominal - ff) + smooth * (nominal - repeated);
            for (int i = 0; i < stages; ++i) {
                const auto& s = shadow[i];
                double w = i == stages - 1 ? 3. : 1.;
                gradient.noalias() += w * (s.q.transpose() * k * difference(s.x.q, targets[i].q) +
                                           s.v.transpose() * d * (s.x.v - targets[i].v));
            }
            Input direction = -decomposition.solve(gradient);
            for (double alpha : {1., .4, .12, 0.}) {
                Input u = project(nominal + alpha * direction, dt);
                const auto trajectory = alpha == 0. ? shadow : simulate(initial, u, model, false);

                double cost = objective(trajectory, targets, k, d, u, ff, smooth, mag, path_active);
                // Reward feasible path advance. At a stationary endpoint both policies share the
                // same objective.
                if (choose)
                    cost -= 3. * (std::min(times.back(), progress + pace * stages * h) - progress) /
                            (stages * h);
                if (cost < best) {
                    best = cost;
                    plan = u;
                    winning = pace;
                }
            }
        }
        if (!std::isfinite(best) || !plan.allFinite())
            throw std::runtime_error("nonfinite horizon solution");
        rate = selected_rate = winning;
        phase = progress;
        previous_plan = plan;
        last_tau = plan.head<7>();
        // A newer command supersedes predicted arrivals overtaken by a revised delay estimate.
        while (!commands.empty() && commands.back().at >= t + horizon) commands.pop_back();
        commands.push_back({t + horizon, last_tau});
        return last_tau;
    }
};

struct ProgressMpc::Impl {
    Controller solver;
    bool seeded = false, path = false;
    double last_knot = 0., anchor = 0.;
    V previous_q = V::Zero(), previous_v = V::Zero();
    Impl(const Mounts& c,const M& m,const V& d,const V& lo,const V& hi,const V& cap,const V& rates,double h)
        : solver(c,m,d,lo,hi,cap,rates,h,true) {
        solver.set_tracking_weights(.00004447,19.8214);
    }
};
ProgressMpc::ProgressMpc(const Mounts& c,const M& m,const V& d,const V& lo,const V& hi,
                         const V& cap,const V& rates,double h)
    : impl(std::make_unique<Impl>(c,m,d,lo,hi,cap,rates,h)) {}
ProgressMpc::~ProgressMpc() = default;
void ProgressMpc::set_tracking_weights(double stiffness_time_squared, double change_weight) {
    impl->solver.set_tracking_weights(stiffness_time_squared, change_weight);
}
V ProgressMpc::solve(double t,const V& q,const V& v,const V& rq,const V& rv,const S& k,const S& d,
                     double kg,double observed,const V& measured,const V& oq,const V& ov,
                     const V& applied,double delay,double path_rate_limit) {
    auto& x = *impl;
    if (!x.seeded) {
        x.previous_q=q; x.previous_v.setZero(); x.last_knot=t; x.seeded=true;
    }
    if (t>x.last_knot && (!rq.isApprox(x.previous_q,1e-12) || !rv.isApprox(x.previous_v,1e-12))) {
        if (!x.path) {
            x.anchor=x.last_knot;
            x.solver.set_path({0.,t-x.anchor},{x.previous_q,rq},{x.previous_v,rv},x.anchor);
            x.path=true;
        } else {
            x.solver.append_path_point(t-x.anchor,rq,rv);
        }
        x.previous_q=rq; x.previous_v=rv; x.last_knot=t;
    } else if (x.path && rv.isZero() && x.solver.phase>=x.last_knot-x.anchor-1e-9) {
        x.solver.clear_path(); x.path=false;
    }
    if (!x.path) x.last_knot=t;
    x.solver.horizon=delay;
    x.solver.path_rate_limit=path_rate_limit;
    return x.solver.step(t,q,v,rq,rv,k,d,kg,observed,measured,oq,ov,applied);
}
}  // namespace wired
