#include <arm_v2_cat_interfaces/action/move_arm.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <QComboBox>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <array>
#include <optional>
#include <mutex>

namespace arm_v2_cat
{
/** RViz's planning dock uses the same independent actions as the existing Qt windows. */
class PlanningPanel final : public rviz_common::Panel
{
public:
    PlanningPanel() : rviz_common::Panel()
    {
        auto *layout = new QGridLayout(this);
        target_ = new QComboBox(this);
        target_->addItems({"末端目标", "initial"});
        layout->addWidget(new QLabel("目标", this), 0, 0);
        layout->addWidget(target_, 0, 1, 1, 2);
        const auto button = [&](const QString &name, int row, int col, auto callback) {
            auto *control = new QPushButton(name, this);
            layout->addWidget(control, row, col);
            connect(control, &QPushButton::clicked, this, callback);
            return control;
        };
        plan_ = button("规划", 1, 0, [this]() { plan(false); });
        execute_ = button("执行", 1, 1, [this]() { send(action(MoveArm::Goal::GOAL_EXECUTE_PLAN)); });
        plan_execute_ = button("规划并执行", 1, 2, [this]() { plan(true); });
        plan_->setEnabled(false);
        execute_->setEnabled(false);
        plan_execute_->setEnabled(false);
        button("清除预览", 2, 0, [this]() { send(action(MoveArm::Goal::GOAL_CLEAR_PLAN)); });
        button("停止", 2, 1, [this]() { stop(); });
        readiness_ = new QLabel("等待规划后端和关节反馈。", this);
        readiness_->setWordWrap(true);
        layout->addWidget(readiness_, 3, 0, 1, 3);
        status_ = new QLabel(this);
        status_->setWordWrap(true);
        layout->addWidget(status_, 4, 0, 1, 3);
        layout->setRowStretch(5, 1);
        poll_ = new QTimer(this);
        poll_->setInterval(40);
        connect(poll_, &QTimer::timeout, this, [this]() { poll(); });
        poll_->start();
    }

    void onInitialize() override
    {
        rviz_common::Panel::onInitialize();
        node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
        {
            constexpr std::size_t i = 0;
            const std::string ns = "/right/";
            sides_[i].motion = rclcpp_action::create_client<MoveArm>(node_, ns + "move_arm");
            sides_[i].mode = node_->create_client<Mode>(ns + "set_direct_mode");
            sides_[i].stop = node_->create_publisher<std_msgs::msg::Empty>(ns + "manual_takeover", 1);
            sides_[i].sub = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                ns + "panel_pose_target", rclcpp::QoS(1).transient_local(),
                [targets=targets_, i](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
                    std::scoped_lock lock(targets->mutex);
                    targets->data[i] = *message;
                });
        }
        const auto retained = rclcpp::QoS(1).transient_local();
        ready_sub_ = node_->create_subscription<std_msgs::msg::Bool>("/right/control_ready", retained,
            [targets=targets_](std_msgs::msg::Bool::ConstSharedPtr message) {
                std::scoped_lock lock(targets->mutex);
                targets->ready = message->data;
            });
        plan_sub_ = node_->create_subscription<std_msgs::msg::Bool>("/right/plan_available", retained,
            [targets=targets_](std_msgs::msg::Bool::ConstSharedPtr message) {
                std::scoped_lock lock(targets->mutex);
                targets->has_plan = message->data;
            });
    }

private:
    using MoveArm = arm_v2_cat_interfaces::action::MoveArm;
    using Mode = std_srvs::srv::SetBool;
    using Handle = rclcpp_action::ClientGoalHandle<MoveArm>;
    struct Side {
        rclcpp_action::Client<MoveArm>::SharedPtr motion;
        rclcpp::Client<Mode>::SharedPtr mode;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub;
    };
    std::array<Side, 1> sides_;
    struct Targets {
        std::mutex mutex;
        std::array<std::optional<geometry_msgs::msg::PoseStamped>, 1> data;
        bool ready = false, has_plan = false;
    };
    std::shared_ptr<Targets> targets_ = std::make_shared<Targets>();
    rclcpp::Node::SharedPtr node_;
    QComboBox *target_;
    QLabel *readiness_, *status_;
    QPushButton *plan_, *plan_execute_, *execute_;
    QTimer *poll_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_, plan_sub_;
    int owner_ = -1;
    bool execute_next_ = false, cancel_pending_ = false;
    std::optional<MoveArm::Goal> waiting_mode_;
    std::optional<rclcpp::Client<Mode>::SharedFuture> mode_future_;
    std::shared_future<Handle::SharedPtr> pending_;
    std::shared_future<Handle::WrappedResult> result_;

    static MoveArm::Goal action(uint8_t kind)
    {
        MoveArm::Goal goal;
        goal.goal_type = kind;
        return goal;
    }

    void send(const MoveArm::Goal &goal, bool continuation = false)
    {
        if (!node_ || (!continuation && owner_ >= 0)) { return; }
        if (!continuation) { owner_ = 0; }
        auto &side = sides_[owner_];
        if (!side.motion->action_server_is_ready()) {
            owner_ = -1;
            status_->setText("未连接独立规划后端。");
            return;
        }
        pending_ = side.motion->async_send_goal(goal);
        status_->setText("等待规划后端……");
    }

    void plan(bool execute)
    {
        if (!node_ || owner_ >= 0) { return; }
        const int index = 0;
        auto goal = action(target_->currentIndex() == 0 ? MoveArm::Goal::GOAL_POSE : MoveArm::Goal::GOAL_NAMED_STATE);
        if (target_->currentIndex() == 0) {
            std::scoped_lock lock(targets_->mutex);
            if (!targets_->data[index]) { status_->setText("请先设置末端目标。"); return; }
            goal.target_pose = *targets_->data[index];
            goal.end_effector_link = "right_tool0";
        } else { goal.named_state = "initial"; }
        if (!sides_[index].mode->service_is_ready()) { status_->setText("未连接后端。"); return; }
        owner_ = index;
        execute_next_ = execute;
        waiting_mode_ = goal;
        auto request = std::make_shared<Mode::Request>();
        request->data = false;
        mode_future_ = sides_[index].mode->async_send_request(request).future.share();
        status_->setText("正在切换到轨迹模式……");
    }

    void stop()
    {
        if (!node_) { return; }
        sides_[owner_ >= 0 ? owner_ : 0].stop->publish(std_msgs::msg::Empty{});
        result_ = {};
        waiting_mode_.reset();
        mode_future_.reset();
        cancel_pending_ = pending_.valid();
        if (!cancel_pending_) { owner_ = -1; }
        execute_next_ = false;
        status_->setText("已请求停止。");
    }

    /** Show board and planner readiness independently of the most recent action result. */
    void refresh_readiness()
    {
        std::scoped_lock lock(targets_->mutex);
        const bool backend = node_ && sides_[0].motion && sides_[0].motion->action_server_is_ready();
        const bool ready = backend && targets_->ready;
        const bool target_ready = target_->currentIndex() != 0 || targets_->data[0].has_value();
        plan_->setEnabled(ready && target_ready && owner_ < 0);
        plan_execute_->setEnabled(ready && target_ready && owner_ < 0);
        execute_->setEnabled(ready && targets_->has_plan && owner_ < 0);
        QString message;
        if (!ready) { message = "等待有效关节反馈和控制器就绪。"; }
        else { message = "规划已就绪，可拖动 RViz 末端目标。"; }
        if (readiness_->text() != message) { readiness_->setText(message); }
    }

    void poll()
    {
        using namespace std::chrono_literals;
        refresh_readiness();
        if (owner_ < 0) { return; }
        if (mode_future_ && mode_future_->wait_for(0s) == std::future_status::ready) {
            const bool switched = mode_future_->get()->success;
            mode_future_.reset();
            auto goal = std::move(*waiting_mode_);
            waiting_mode_.reset();
            if (!switched) {
                owner_ = -1;
                status_->setText("无法切换轨迹模式。");
            } else { send(goal, true); }
        }
        if (pending_.valid() && pending_.wait_for(0s) == std::future_status::ready) {
            const auto handle = pending_.get();
            pending_ = {};
            if (cancel_pending_) {
                if (handle) { sides_[owner_].motion->async_cancel_goal(handle); }
                owner_ = -1;
                cancel_pending_ = false;
                return;
            }
            if (!handle) { owner_ = -1; execute_next_ = false; status_->setText("后端未接受请求。"); }
            else { result_ = sides_[owner_].motion->async_get_result(handle); }
        }
        if (result_.valid() && result_.wait_for(0s) == std::future_status::ready) {
            const auto reply = result_.get().result;
            result_ = {};
            status_->setText(reply ? QString::fromStdString(reply->message) : "请求已结束。");
            if (execute_next_ && reply && reply->success) {
                execute_next_ = false;
                send(action(MoveArm::Goal::GOAL_EXECUTE_PLAN), true);
            } else { owner_ = -1; execute_next_ = false; }
        }
    }
};
} // namespace arm_v2_cat

PLUGINLIB_EXPORT_CLASS(arm_v2_cat::PlanningPanel, rviz_common::Panel)
