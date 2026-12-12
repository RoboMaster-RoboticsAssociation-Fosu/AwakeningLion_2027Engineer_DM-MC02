/** Optional joint position candidates for redundant posture adjustment. */
#include "load_control.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace {
using namespace right_arm::load;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Point = trajectory_msgs::msg::JointTrajectoryPoint;

template<int N>
Eigen::Matrix<double,N,1> read_vector(const YAML::Node& yaml, double missing = 0.)
{
    Eigen::Matrix<double,N,1> out;
    for (int i = 0; i < N; ++i) {
        const auto value = yaml[static_cast<std::size_t>(i)];
        out[i] = value.IsNull() ? missing : value.as<double>();
    }
    return out;
}

struct Settings {
    Tuning tuning;
    Wrench stiffness;
    Eigen::Vector3d payload_com;
};

Settings read_settings()
{
    const auto config = YAML::LoadFile(ament_index_cpp::get_package_share_directory(
        "right_arm_impedance_sim") + "/config/impedance.yaml");
    const auto motor = config["motor_catalogue"];
    const auto tune = config["load_compensation_preview"];
    const auto gains = tune["gains"];
    Settings out;
    out.payload_com = read_vector<3>(config["nominal_payload_com_from_tcp_m"]);
    auto& t = out.tuning;
    const Joint ratio = read_vector<8>(config["motor_signed_ratio"]).head<7>().cwiseAbs();
    t.continuous = ratio.cwiseProduct(read_vector<7>(motor["rated_Nm"]));
    const double grip_reserve = motor["grip_coordinate_reserve_Nm"].as<double>();
    t.continuous[6] -= grip_reserve;
    const double inf = std::numeric_limits<double>::infinity();
    t.low = read_vector<7>(config["h7_joint_limits_rad"]["lower"], -inf);
    t.high = read_vector<7>(config["h7_joint_limits_rad"]["upper"], inf);
    t.search_period = tune["posture_search_period_s"].as<double>();
    t.smoothing = tune["posture_smoothing_s"].as<double>();
    t.posture_speed = tune["posture_speed_rad_s"].as<double>();
    t.demand_scale = tune["posture_speed_scale_N"].as<double>();
    t.search_step = tune["posture_search_step_rad"].as<double>();
    t.distance_cost = tune["posture_distance_cost"].as<double>();
    out.stiffness << read_vector<3>(gains["linear_stiffness"]), read_vector<3>(gains["angular_stiffness"]);
    return out;
}

class PostureWorker {
public:
    struct Input {
        Joint reference;
        Joint measured;
        double payload;
        Eigen::Vector2d fingers;
        Clock::time_point at;
        uint32_t generation;
    };
    struct Result { Input input; PostureResult posture; };
    explicit PostureWorker(const Settings& settings)
        : algorithm_(settings.tuning), com_(settings.payload_com), stiffness_(settings.stiffness), thread_([this] { run(); }) {}
    ~PostureWorker()
    {
        { std::lock_guard lock(mutex_); stop_ = true; }
        wake_.notify_one();
        thread_.join();
    }

    void offer(Input input)
    {
        { std::lock_guard lock(mutex_); input_ = std::move(input); }
        wake_.notify_one();
    }
    std::optional<Result> take()
    {
        std::lock_guard lock(mutex_);
        return std::exchange(result_, std::nullopt);
    }

private:
    void run()
    {
        auto previous = Clock::time_point{};
        uint32_t gen = 0;
        for (;;) {
            Input job;
            {
                std::unique_lock lock(mutex_);
                wake_.wait(lock, [this] { return stop_ || input_.has_value(); });
                if (stop_) return;
                job = *input_;
                input_.reset();
            }
            const double elapsed = std::chrono::duration<double>(job.at - previous).count();
            if (gen != job.generation || elapsed > .2) algorithm_.reset();
            gen = job.generation;
            previous = job.at;
            const double stamp = std::chrono::duration<double>(job.at.time_since_epoch()).count();
            // The real planner rejects any segment that fails collision, joint or pose checks.
            const auto reference = forward(job.reference);
            const auto measured = forward(job.measured);
            const Eigen::AngleAxisd rotation(reference.rotation * measured.rotation.conjugate());
            Wrench demand;
            demand << reference.position - measured.position, rotation.angle() * rotation.axis();
            auto posture = algorithm_.step(stamp, std::clamp(elapsed, .005, .08), job.reference,
                stiffness_.cwiseProduct(demand), job.payload, com_, job.fingers);
            std::lock_guard lock(mutex_);
            result_ = Result{job, posture};
        }
    }

    RedundantPosture algorithm_;
    Eigen::Vector3d com_;
    Wrench stiffness_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::optional<Input> input_;
    std::optional<Result> result_;
    bool stop_{false};
    std::thread thread_;
};

class HostPostureNode : public rclcpp::Node {
public:
    HostPostureNode() : Node("host_posture"), posture_(read_settings())
    {
        grant_sub_ = create_subscription<std_msgs::msg::UInt64>("/right_arm/host_grant", 1,
            [this](const std_msgs::msg::UInt64& msg) {
                if (msg.data != grant_) {
                    ++generation_;
                    reference_at_ = feedback_at_ = {};
                }
                grant_ = msg.data;
                grant_at_ = Clock::now();
            });
        reference_sub_ = create_subscription<Point>("/right/host_load_reference", 1,
            [this](const Point& msg) {
                if (msg.positions.size() != 7) {
                    reference_at_ = {};
                    ++generation_;
                    return;
                }
                reference_ = Eigen::Map<const Joint>(msg.positions.data());
                reference_at_ = reference_.allFinite() ? Clock::now() : Clock::time_point{};
            });
        state_sub_ = create_subscription<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState& msg) {
                if (msg.position.size() < 7) {
                    feedback_at_ = {};
                    return;
                }
                measured_ = Eigen::Map<const Joint>(msg.position.data());
                fingers_ = msg.position.size() >= 9
                    ? Eigen::Vector2d(msg.position[7], msg.position[8]) : Eigen::Vector2d::Zero().eval();
                feedback_at_ = measured_.allFinite() && fingers_.allFinite() ? Clock::now() : Clock::time_point{};
            });
        payload_sub_ = create_subscription<std_msgs::msg::Float64>("/right/known_payload", 1,
            [this](const std_msgs::msg::Float64& msg) {
                if (std::isfinite(msg.data) && msg.data >= 0.) payload_ = msg.data;
            });
        allowed_sub_ = create_subscription<std_msgs::msg::Bool>("/right/host_posture_allowed", 1,
            [this](const std_msgs::msg::Bool& msg) {
                if (allowed_ && !msg.data) ++generation_;
                allowed_ = msg.data;
            });
        output_ = create_publisher<Point>("/right/host_posture_candidate", 1);
        timer_ = create_wall_timer(20ms, [this] { tick(); });
    }

private:
    void tick()
    {
        const auto now = Clock::now();
        if (!allowed_ || !grant_ || now - grant_at_ >= 100ms ||
            now - feedback_at_ >= 100ms || now - reference_at_ >= 100ms) {
            if (active_) { ++generation_; active_ = false; }
            return;
        }
        active_ = true;
        posture_.offer({reference_, measured_, payload_, fingers_, now, generation_});
        const auto result = posture_.take();
        if (!result || result->input.generation != generation_ || now - result->input.at >= 100ms) return;
        Point candidate;
        candidate.positions.assign(result->posture.reference.data(), result->posture.reference.data() + 7);
        candidate.velocities.assign(result->posture.velocity.data(), result->posture.velocity.data() + 7);
        output_->publish(candidate);
    }

    PostureWorker posture_;
    uint64_t grant_{0};
    uint32_t generation_{0};
    Clock::time_point grant_at_{}, reference_at_{}, feedback_at_{};
    Joint reference_{Joint::Zero()}, measured_{Joint::Zero()};
    Eigen::Vector2d fingers_{Eigen::Vector2d::Zero()};
    double payload_{0.};
    bool allowed_{false}, active_{false};
    rclcpp::Subscription<Point>::SharedPtr reference_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr payload_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr allowed_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr grant_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
    rclcpp::Publisher<Point>::SharedPtr output_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HostPostureNode>());
    rclcpp::shutdown();
}
