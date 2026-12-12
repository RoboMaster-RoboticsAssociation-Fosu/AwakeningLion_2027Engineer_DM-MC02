#include "load_control.hpp"
#include "standalone.hpp"

#include <yaml-cpp/yaml.h>
#include <curl/curl.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace right_arm::load;
using Clock = std::chrono::steady_clock;
using Json = nlohmann::json;

struct Settings {
    Tuning control;
    Wrench kp, kd;
};

template <int N>
Eigen::Matrix<double, N, 1> vector(const YAML::Node& source, double missing = 0.)
{
    Eigen::Matrix<double, N, 1> result;
    for (int i = 0; i < N; ++i) {
        const auto value = source[static_cast<std::size_t>(i)];
        result[i] = value.IsNull() ? missing : value.as<double>();
    }
    return result;
}

Settings settings(const std::string& path)
{
    const auto root = YAML::LoadFile(path);
    const auto motor = root["motor_catalogue"];
    const auto tune = root["load_compensation_preview"];
    const auto gains = tune["gains"];
    const auto ratio = vector<7>(root["motor_signed_ratio"]).cwiseAbs().eval();
    Settings out;
    out.control.peak = ratio.cwiseProduct(vector<7>(motor["peak_Nm"]));
    out.control.continuous = ratio.cwiseProduct(vector<7>(motor["rated_Nm"]));
    const double reserve = motor["grip_coordinate_reserve_Nm"].as<double>();
    out.control.peak[6] -= reserve;
    out.control.continuous[6] -= reserve;
    const double inf = std::numeric_limits<double>::infinity();
    out.control.low = vector<7>(root["h7_joint_limits_rad"]["lower"], -inf);
    out.control.high = vector<7>(root["h7_joint_limits_rad"]["upper"], inf);
    out.control.integral_gain = vector<6>(tune["bias_rate"]);
    out.control.return_damping = tune["bias_direction_damping_Ns_m"].as<double>();
    out.control.search_period = tune["posture_search_period_s"].as<double>();
    out.control.smoothing = tune["posture_smoothing_s"].as<double>();
    out.control.posture_speed = tune["posture_speed_rad_s"].as<double>();
    out.control.demand_scale = tune["posture_speed_scale_N"].as<double>();
    out.control.search_step = tune["posture_search_step_rad"].as<double>();
    out.control.distance_cost = tune["posture_distance_cost"].as<double>();
    out.kp << vector<3>(gains["linear_stiffness"]), vector<3>(gains["angular_stiffness"]);
    out.kd << vector<3>(gains["linear_damping"]), vector<3>(gains["angular_damping"]);
    return out;
}

std::vector<std::string> fields(const std::string& row)
{
    std::vector<std::string> columns;
    std::istringstream input(row);
    for (std::string entry; std::getline(input, entry, ',');) { columns.push_back(entry); }
    if (!columns.empty() && !columns.back().empty() && columns.back().back() == '\r') { columns.back().pop_back(); }
    return columns;
}

std::vector<Feedback> load_samples(const std::string& path)
{
    std::ifstream file(path);
    std::string line;
    if (!std::getline(file, line)) { throw std::runtime_error("Cannot read feedback CSV"); }
    const auto labels = fields(line);
    std::array<std::size_t, 3> index{};
    for (std::size_t i = 0; i < index.size(); ++i) {
        const std::array keys{"q0", "v0", "tau0"};
        const auto it = std::find(labels.begin(), labels.end(), keys[i]);
        if (it == labels.end()) { throw std::runtime_error("Invalid feedback columns"); }
        index[i] = static_cast<std::size_t>(std::distance(labels.begin(), it));
    }
    std::vector<Feedback> rows;
    while (std::getline(file, line)) {
        const auto cols = fields(line);
        Feedback sample{0., Joint::Zero(), Joint::Zero(), Joint::Zero(), Joint::Zero(),
                        Joint::Zero(), Joint::Zero(), std::nullopt};
        for (int i = 0; i < sample.position.size(); ++i) {
            const auto j = static_cast<std::size_t>(i);
            sample.position[i] = std::stod(cols.at(index[0]+j));
            sample.speed[i] = std::stod(cols.at(index[1]+j));
            sample.base[i] = std::stod(cols.at(index[2]+j));
        }
        sample.support = gravity(sample.position);
        rows.push_back(sample);
    }
    if (rows.empty()) { throw std::runtime_error("No arm feedback in CSV"); }
    return rows;
}

/** The native FCL checker samples the same segments as the VR simulation. */
class Contacts {
public:
    explicit Contacts(const std::string& model)
        : scene_(model), state_(scene_.initial()),
          step_(YAML::LoadFile((std::filesystem::path(model) / "policy.yaml").string())
                    ["trajectory_check_step_rad"].as<double>())
    {
        if (!std::isfinite(step_) || step_ <= 0.) { throw std::invalid_argument("Invalid FCL sampling interval"); }
        for (const auto* axis : axes_) { state_.at(axis); }
    }

    bool clear(const Angles& from, const Angles& to)
    {
        const int count = std::max(1, static_cast<int>(std::ceil((to - from).cwiseAbs().maxCoeff() / step_)));
        for (int i = 1; i <= count; ++i) {
            const Angles q = from + (static_cast<double>(i) / count) * (to - from);
            for (int j = 0; j < q.size(); ++j) { state_.at(axes_[static_cast<std::size_t>(j)]) = q[j]; }
            if (!scene_.valid(state_)) { return false; }
        }
        return true;
    }

private:
    static constexpr std::array axes_{
        "right_link_002_joint", "right_link_003_joint", "right_link_004_joint", "right_link_005_joint",
        "right_link_006_joint", "right_link_007_joint", "right_link_008_joint",
        "right_link_009_1_joint", "right_link_009_2_joint"};
    right_arm::Scene scene_;
    right_arm::Snapshot state_;
    double step_;
};

double ms(Clock::duration elapsed)
{
    return std::chrono::duration<double, std::milli>(elapsed).count();
}

Json stats(std::vector<double> values)
{
    if (values.empty()) { return nullptr; }
    std::sort(values.begin(), values.end());
    const auto percentile = [&](double p) {
        const auto x = static_cast<double>(values.size() - 1) * p;
        const auto low = static_cast<std::size_t>(x);
        const auto high = static_cast<std::size_t>(std::ceil(x));
        return values[low] + (x-static_cast<double>(low)) * (values[high] - values[low]);
    };
    return {{"p50_ms", percentile(.50)}, {"p95_ms", percentile(.95)},
            {"p99_ms", percentile(.99)}, {"max_ms", values.back()}};
}

/** A bounded mailbox keeps FCL out of the deadline-sensitive control thread. */
class PostureWorker {
public:
    PostureWorker(const Tuning& tuning, const std::string& model)
        : posture_(tuning), contacts_(model), thread_([this] { work(); }) {}
    ~PostureWorker()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            done_ = true;
        }
        ready_.notify_one();
        thread_.join();
    }

    void offer(double stamp, const Joint& reference, const Wrench& bias)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (job_) { ++overwritten_; }
            job_ = Job{stamp, Clock::now(), reference, bias};
        }
        ready_.notify_one();
    }

    Json measurements()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return {{"count", elapsed_.size()}, {"search", stats(elapsed_)}, {"age", stats(age_)},
                {"replaced_input", overwritten_}};
    }

private:
    struct Job {
        double stamp;
        Clock::time_point submitted;
        Joint reference;
        Wrench bias;
    };

    void work()
    {
        std::optional<double> previous;
        for (;;) {
            Job job;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [this] { return done_ || job_.has_value(); });
                if (done_) { return; }
                job = *job_;
                job_.reset();
            }
            const auto started = Clock::now();
            const double dt = previous ? std::min(.12, job.stamp - *previous) : .04;
            previous = job.stamp;
            const auto result = posture_.step(job.stamp, dt, job.reference, job.bias, 0.,
                Eigen::Vector3d::Zero(), Eigen::Vector2d::Constant(.2617993877991494),
                [this](const Angles& from, const Angles& to) { return contacts_.clear(from, to); });
            const auto finished = Clock::now();
            if (result.searched) {
                std::lock_guard<std::mutex> lock(mutex_);
                elapsed_.push_back(ms(finished-started));
                age_.push_back(ms(finished-job.submitted));
            }
        }
    }

    RedundantPosture posture_;
    Contacts contacts_;
    std::mutex mutex_;
    std::condition_variable ready_;
    bool done_ = false;
    std::optional<Job> job_;
    unsigned overwritten_ = 0;
    std::vector<double> elapsed_, age_;
    std::thread thread_;
};
/** Compute on ordinary H7 telemetry with the live service remaining the sole writer. */
Json shadow(const Settings& config, int count)
{
    const auto deleter = [](CURL* curl) { curl_easy_cleanup(curl); };
    std::unique_ptr<CURL, decltype(deleter)> curl(curl_easy_init(), deleter);
    if (!curl) { throw std::runtime_error("Cannot initialize bridge observation client"); }
    std::string body;
    curl_easy_setopt(curl.get(), CURLOPT_URL, "http://127.0.0.1:8080/api/arm");
    curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT_MS, 1000L);
    curl_easy_setopt(curl.get(), CURLOPT_FAILONERROR, 1L);
    curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &body);
    const auto receive = +[](char* bytes, std::size_t size, std::size_t n, void* context) -> std::size_t {
        const auto length = size*n;
        auto& buffer = *static_cast<std::string*>(context);
        if (buffer.size() + length > 65536) { return 0; }
        buffer.append(bytes, length);
        return length;
    };
    curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, receive);
    LoadControl control(config.control);
    std::uint32_t session = 0, stamp = 0;
    bool enabled = false;
    Joint anchor = Joint::Zero();
    std::vector<double> timing;
    const auto limit = Clock::now() + std::chrono::seconds(20);
    while (static_cast<int>(timing.size()) < count && Clock::now() < limit) {
        body.clear();
        const auto status = curl_easy_perform(curl.get());
        if (status != CURLE_OK) { throw std::runtime_error(curl_easy_strerror(status)); }
        const auto snapshot = Json::parse(body);
        const auto& feedback = snapshot.at("feedback");
        if (snapshot.value("usb_feedback_live", false) && !feedback.is_null() &&
            (feedback.value("valid_mask", 0) & 127) == 127 &&
            (feedback.value("motion_feedback_mask", 0) & 127) == 127) {
            const auto next_session = feedback.at("session").get<std::uint32_t>();
            const auto next_stamp = feedback.at("time_ms").get<std::uint32_t>();
            if (next_session != session || next_stamp != stamp) {
                const auto joints = [&](const char* name) {
                    const auto& values = feedback.at(name);
                    Joint result;
                    for (int i = 0; i < result.size(); ++i) {
                        const auto& value = values.at(static_cast<std::size_t>(i));
                        result[i] = value.is_number() ? value.get<double>() : std::numeric_limits<double>::quiet_NaN();
                    }
                    return result;
                };
                const Joint position = joints("position"), velocity = joints("velocity_rad_s");
                Joint torque = joints("feedback_torque_nm");
                const auto& eighth = feedback.at("feedback_torque_nm").at(7);
                if (eighth.is_number()) { torque[6] += eighth.get<double>(); }
                if (position.allFinite() && velocity.allFinite() && torque.allFinite()) {
                    enabled = (feedback.value("flags", 0) & 1) != 0;
                    if (next_session != session || next_stamp < stamp || next_stamp - stamp > 150) {
                        control.reset();
                        anchor = position;
                    }
                    session = next_session;
                    stamp = next_stamp;
                    const Joint desired = enabled ? joints("applied_target") : anchor;
                    const auto begin = Clock::now();
                    const auto load = gravity(position);
                    const Joint effort = control.step(
                        Feedback{static_cast<double>(stamp)*.001, position, velocity, Joint::Zero(),
                                 Joint::Zero(), load, torque, std::nullopt},
                        desired.allFinite() ? desired : anchor, Joint::Zero(), config.kp, config.kd);
                    if (!effort.allFinite()) { throw std::runtime_error("Nonfinite shadow effort"); }
                    timing.push_back(ms(Clock::now()-begin));
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (static_cast<int>(timing.size()) != count) { throw std::runtime_error("Insufficient fresh bridge feedback"); }
    return {{"implementation", "C++"}, {"fresh_feedback_frames", timing.size()}, {"session", session},
            {"last_device_ms", stamp}, {"h7_enabled_at_last_sample", enabled}, {"compute", stats(timing)}};
}

}  // namespace

int main(int argc, char** argv)
try {
    if (argc < 4 || argc > 5) {
        throw std::invalid_argument("usage: bench_pi_load_cpp CONFIG H7_CSV|--shadow ITERATIONS [FCL_MODEL]");
    }
    const auto config = settings(argv[1]);
    const auto iterations = std::stoi(argv[3]);
    if (iterations <= 0) { throw std::invalid_argument("iterations must be positive"); }
    if (std::string(argv[2]) == "--shadow") {
        std::cout << shadow(config, iterations).dump(2) << '\n';
        return 0;
    }
    const auto rows = load_samples(argv[2]);
    std::unique_ptr<PostureWorker> worker;
    if (argc == 5) { worker = std::make_unique<PostureWorker>(config.control, argv[4]); }
    LoadControl controller(config.control);
    const Joint offset = (Joint() << .012, .021, .028, -.016, .011, -.017, .008).finished();
    std::vector<double> measured, cycle;
    measured.reserve(iterations);
    cycle.reserve(iterations);
    unsigned late = 0;
    std::int64_t skipped = 0;
    auto deadline = Clock::now();
    constexpr auto period = std::chrono::milliseconds(5);
    for (int i = 0; i < iterations + 160; ++i) {
        if (worker) {
            const auto now = Clock::now();
            if (now - deadline >= period) {
                const auto missed = (now-deadline) / period;
                deadline += missed * period;
                if (i >= 160) { skipped += missed; }
            }
            std::this_thread::sleep_until(deadline);
        }
        auto feedback = rows[static_cast<std::size_t>(i) % rows.size()];
        feedback.stamp_s = i * .005;
        const Joint target = (feedback.position + offset).cwiseMax(config.control.low).cwiseMin(config.control.high);
        const auto begin = Clock::now();
        // Keep the gravity query in the timed region, as with live samples.
        feedback.support = gravity(feedback.position);
        const Joint effort = controller.step(feedback, target, Joint::Zero(), config.kp, config.kd);
        const auto after_control = Clock::now();
        if (!effort.allFinite()) { throw std::runtime_error("Nonfinite compensation"); }
        if (worker && i % 8 == 0) { worker->offer(feedback.stamp_s, target, controller.bias()); }
        const auto end = Clock::now();
        if (i >= 160) {
            measured.push_back(ms(after_control-begin));
            cycle.push_back(ms(end-begin));
            if (worker && end > deadline + period) { ++late; }
        }
        deadline += period;
    }
    const auto count_over = std::count_if(measured.begin(), measured.end(), [](double value) { return value > 5.; });
    Json result{{"implementation", "C++"}, {"archived_frames", rows.size()}, {"iterations", iterations},
                {"fast_control", stats(measured)}, {"cycle", stats(cycle)},
                {"fast_over_5_ms", count_over}, {"missed_starts", skipped}, {"completed_late", late},
                {"qp_solves_including_warmup", controller.qp_solves()},
                {"posture_worker", worker ? worker->measurements() : Json(nullptr)}};
    std::cout << result.dump(2) << '\n';
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
