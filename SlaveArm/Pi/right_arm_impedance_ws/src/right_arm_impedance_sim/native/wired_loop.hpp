// Grant-scoped feedback -> MPC / QP / momentum -> effort. ROS supplies only checked references.
#pragma once
#include "arm_bridge_ipc.hpp"
#include "wired_kernel.hpp"
#include <atomic>
#include <cerrno>
#include <mutex>
#include <optional>
#include <poll.h>
#include <system_error>
#include <thread>
class WiredLoop {
    struct Reference {
        V q, v;
        S k, d;
        double mass, opening, at;
        uint32_t revision;
    };
  public:
    struct Sample {
        arm_bridge::State state{};
        uint32_t source = 0, id = 0;
        uint64_t at = 0;
        bool holding = false;
        V sent = V::Zero(), ideal = V::Zero(), budget = V::Zero(), flags = V::Zero();
        uint64_t compute_us = 0;
        std::string error;
        double reference_at = 0.;
        double prediction_s = 0.;
        V slew_limited = V::Zero(), braking_limited = V::Zero();
    };

  private:
    std::unique_ptr<CartesianQP> law;
    const double initial_prediction_s;
    int fd;
    uint32_t session, epoch;
    std::thread thread;
    std::atomic<bool> done{false};
    std::mutex mu;
    std::optional<Reference> ref;
    Sample sample{};
    void run() {
        using namespace arm_bridge;
        std::optional<uint32_t> previous_source, previous_seen;
        double seconds = 0.;
        uint32_t id = 0;
        uint64_t last_valid = now_us();
        Sample current{};
        std::optional<Reference> last_dispatched;
        std::array<uint32_t, 8> last_can_source{};
        std::array<bool, 8> have_can_source{};
        std::array<std::array<uint8_t, 15>, 8> can_delays{};
        std::array<unsigned, 8> can_counts{};
        try {
            uint32_t key[] = {session, epoch};
            if (send(fd, key, sizeof key, MSG_NOSIGNAL) != sizeof key)
                throw std::runtime_error("无法提交 H7 会话标识");
            while (!done) {
                pollfd p{fd, POLLIN, 0};
                int ready = poll(&p, 1, 20);
                if (ready < 0 && errno == EINTR)
                    continue;
                if (ready < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL)))
                    throw std::runtime_error("桥接已结束本次控制许可");
                if (now_us() - last_valid >= 200000)
                    throw std::runtime_error("阻抗状态确认超时（200 ms）");
                if (!ready)
                    continue;
                State state{};
                // Consume queued snapshots once, compute for the newest one only.
                for (unsigned batch = 0; batch < 64; ++batch) {
                    State next{};
                    auto n = recv(fd, &next, state_record_size, MSG_TRUNC | MSG_DONTWAIT);
                    if (n < 0 && errno == EAGAIN)
                        break;
                    if (n != state_record_size)
                        throw std::runtime_error("桥接状态记录已中断");
                    state = next;
                }
                if (!state.received_us)
                    continue;
                const auto *b = state.body.data();
                auto now = now_us();
                auto stamp = load<uint32_t>(b);
                if (load<uint32_t>(b + 4) != session || load<uint32_t>(b + 8) != epoch ||
                    (b[12] != 1 && b[12] != 2))
                    throw std::runtime_error("H7 已撤销控制许可");
                if (now - state.received_us > 150000 ||
                    (previous_seen && int32_t(stamp - *previous_seen) <= 0))
                    continue;
                previous_seen = stamp;
                std::optional<Reference> r;
                {
                    std::lock_guard<std::mutex> lock(mu);
                    sample.state = state;
                    r = ref;
                }
                if (b[13] != 255) {
                    clear();
                    last_dispatched.reset();
                    if (previous_source) {
                        previous_source.reset();
                        law = law->fresh();
                    }
                    continue;
                }
                last_valid = state.received_us;
                if (!r)
                    continue;
                const auto age = *std::max_element(b + 62, b + 70);
                if (age > 150)
                    continue;
                auto dt = previous_source ? uint32_t(stamp - *previous_source) : 5u;
                if (dt > 150) {
                    last_dispatched.reset();
                    law = law->fresh();
                    previous_source.reset();
                    clear();
                    continue;
                }
                const double t = seconds + dt * .001;
                V q, v, tau, source_times;
                for (int i = 0; i < 7; ++i) {
                    q[i] = (i == 6 ? load<int32_t>(b + 26) : load<int16_t>(b + 14 + 2 * i)) / 5000.;
                    v[i] = load<int16_t>(b + 30 + 2 * i) / 1000.;
                    tau[i] = load<int16_t>(b + 46 + 2 * i) / 200.;
                    source_times[i] = t - .001 * (i == 6 ? std::max(b[68], b[69]) : b[62 + i]);
                }
                tau[6] += load<int16_t>(b + 60) / 200.;
                // Both fields are from the H7 clock. Count a completed source
                // once per drive, even when several fast frames report it.
                double slowest_median = 0.;
                bool have_all_delays = true;
                for (unsigned axis = 0; axis < 8; ++axis) {
                    const uint8_t source_age = b[70 + axis], delay = b[78 + axis];
                    const uint32_t source = stamp - source_age;
                    auto &count = can_counts[axis];
                    auto &samples = can_delays[axis];
                    if (have_can_source[axis] && uint32_t(stamp - last_can_source[axis]) > 150) {
                        have_can_source[axis] = false;
                        count = 0;
                    }
                    if (source_age <= 150 && delay <= source_age &&
                        (!have_can_source[axis] || int32_t(source - last_can_source[axis]) > 0)) {
                        samples[count++ % samples.size()] = delay;
                        have_can_source[axis] = true;
                        last_can_source[axis] = source;
                    }
                    const auto size = std::min<size_t>(count, samples.size());
                    if (size < 3 || uint32_t(stamp - last_can_source[axis]) > 150) {
                        have_all_delays = false;
                        continue;
                    }
                    auto sorted = samples;
                    std::nth_element(sorted.begin(), sorted.begin() + size / 2, sorted.begin() + size);
                    slowest_median = std::max(slowest_median, double(sorted[size / 2]));
                }
                law->horizon = have_all_delays ? slowest_median * .001 : initial_prediction_s;
                bool hold = now * 1.e-6 - r->at >= .12;
                if (hold) {
                    if (b[12] != 2 || !last_dispatched)
                        continue;
                    r = last_dispatched;
                }
                if (!last_dispatched &&
                    ((q - r->q).cwiseAbs().maxCoeff() > .025 || r->v.cwiseAbs().maxCoeff() > .10))
                    continue;
                V velocity = hold ? V::Zero().eval() : r->v;
                const auto start = now_us();
                V output = law->step(t, q, v, r->q, velocity, r->at + (hold ? .12 : 0.), r->k, r->d,
                                     r->mass, t - age * .001, tau, q, v, tau, source_times);
                previous_source = stamp;
                seconds = t;
                std::array<uint8_t, effort_size> cmd{};
                if (!++id)
                    ++id;
                store(cmd.data(), session);
                store(cmd.data() + 4, id);
                cmd[8] = 12;
                store(cmd.data() + 10, epoch);
                store(cmd.data() + 14, stamp);
                store(cmd.data() + 18, r->revision);
                for (int i = 0; i < 7; ++i) {
                    if (!std::isfinite(output[i]) || std::abs(output[i]) > 163.835)
                        throw std::runtime_error("力矩超出协议范围");
                    store<int16_t>(cmd.data() + 22 + 2 * i, std::lrint(output[i] * 200));
                }
                store<uint16_t>(cmd.data() + 36, std::lrint(r->opening * 10000));
                if (now_us() - state.received_us > 150000)
                    continue;
                auto result = send(fd, cmd.data(), cmd.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
                if (result < 0 && (errno == EAGAIN || errno == EINTR))
                    continue;
                if (result != ssize_t(cmd.size()))
                    throw std::runtime_error("无法传送本次力矩");
                last_dispatched = r;
                current.state = state;
                current.source = stamp;
                current.id = id;
                current.at = now_us();
                current.holding = hold;
                current.sent = output;
                current.ideal = law->requested;
                current.budget = law->headroom;
                current.flags = (law->limited + 8 * law->peak_limited).cast<double>();
                current.compute_us = current.at - start;
                current.reference_at = r->at;
                current.prediction_s = law->horizon;
                current.slew_limited = law->slew_limited.cast<double>();
                current.braking_limited = law->braking_limited.cast<double>();
                {
                    std::lock_guard<std::mutex> lock(mu);
                    sample = current;
                }
            }
        } catch (const std::exception &e) {
            std::lock_guard<std::mutex> lock(mu);
            sample.error = e.what();
        }
        shutdown(fd, SHUT_RDWR);
    }

  public:
    WiredLoop(const CartesianQP &model, int port, uint32_t s, uint32_t e)
        : law(model.fresh()), initial_prediction_s(model.horizon), session(s), epoch(e) {
        fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
        if (fd < 0)
            throw std::system_error(errno, std::generic_category());
        socklen_t len;
        auto addr = arm_bridge::endpoint(port, len);
        if (connect(fd, reinterpret_cast<sockaddr *>(&addr), len) < 0) {
            int error = errno;
            ::close(fd);
            throw std::system_error(error, std::generic_category(), "arm_bridge");
        }
        try {
            thread = std::thread(&WiredLoop::run, this);
        } catch (...) {
            ::close(fd);
            throw;
        }
    }
    ~WiredLoop() { close(); }
    void close() {
        done = true;
        if (fd >= 0) {
            shutdown(fd, SHUT_RDWR);
            if (thread.joinable())
                thread.join();
            ::close(fd);
            fd = -1;
        }
    }
    void reference(V q, V v, S k, S d, double mass, double jaw, double at, uint32_t rev) {
        if (!q.allFinite() || !v.allFinite() || !k.allFinite() || !d.allFinite() ||
            !std::isfinite(at + mass + jaw) || !rev || jaw < 0 || jaw > 1 || mass < 0)
            throw std::invalid_argument("invalid planned reference");
        std::lock_guard<std::mutex> lock(mu);
        ref = Reference{q, v, k, d, mass, jaw, at, rev};
    }
    void clear() {
        std::lock_guard<std::mutex> lock(mu);
        ref.reset();
    }
    Sample last() {
        std::lock_guard<std::mutex> lock(mu);
        return sample;
    }
};
