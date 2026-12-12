    /** Resolve RViz/Qt frames against the same live transforms used for preview. */
    Eigen::Isometry3d target_in_world(const geometry_msgs::msg::PoseStamped &message, bool position_only = false)
    {
        const auto local = panel::transform(message.pose, position_only);
        if (message.header.frame_id == "world") { return local; }
        if (message.header.frame_id.empty()) { throw std::invalid_argument("目标坐标系为空。"); }
        for (const auto &a : arms_) {
            if (message.header.frame_id == a.prefix + "base_link") { return a.base * local; }
        }
        const auto tf = tf_.lookupTransform("world", message.header.frame_id, tf2::TimePointZero);
        geometry_msgs::msg::Pose transform_pose;
        transform_pose.position.set__x(tf.transform.translation.x).set__y(tf.transform.translation.y).set__z(tf.transform.translation.z);
        transform_pose.orientation = tf.transform.rotation;
        return panel::transform(transform_pose) * local;
    }

    void update_energy(const std::optional<Eigen::Isometry3d> &pose)
    {
        if ((pose && cargo_offset_) || (!pose && !energy_pose_)) { return; }
        if (pose && energy_pose_ && pose->matrix().isApprox(energy_pose_->matrix(), 1e-10)) { return; }
        if (pose) { scene_.set_energy(energy_mesh_, *pose, runtime_.get<double>("energy.mesh_scale"), std::nullopt, impedance_); }
        else { scene_.clear_energy(); }
        energy_pose_ = pose;
        if (impedance_ && !pose) {
            // Removing the scene object also releases its simulated payload and marker.
            cargo_offset_.reset();
            falling_ = false;
            fall_speed_ = 0.;
            geometry_msgs::msg::PoseArray empty;
            empty.header.frame_id = "right_base_link";
            empty.header.stamp = now();
            energy_out_->publish(empty);
        }
        if (impedance_ && pose) {
            support_z_ = pose->translation().z() - vertical_radius(*pose); falling_ = false;
            std_msgs::msg::Float64 level; level.data = support_z_ - arms_.front().base.translation().z();
            support_out_->publish(level);
        }
        invalidate_panel_paths();
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            const bool contact_execution = a.execution && std::isfinite(a.execution->contact_from);
            if (contact_execution || (a.instant && a.panel_contact)) {
                detach(index, "能量目标已移动，旧轨迹已停止。", false);
            } else if (a.panel_contact) {
                a.target.reset();
                a.panel_contact = false;
            }
        }
    }

    /** Native replacement for the MoveIt action endpoints used by the unchanged Qt panels. */
    void setup_panel(int index)
    {
        auto &a = arms_[index];
        if (tool_only_ || host_load_) { a.direct=true; a.source="tool"; }
        const std::string ns = "/" + a.side + "/";
        const auto retained = rclcpp::QoS(1).reliable().transient_local();
        a.ready_pub = create_publisher<std_msgs::msg::Bool>(ns + "control_ready", retained);
        a.mode_pub = create_publisher<std_msgs::msg::Bool>(ns + "direct_mode", retained);
        a.plan_pub = create_publisher<std_msgs::msg::Bool>(ns + "plan_available", retained);
        a.collision_pub = create_publisher<std_msgs::msg::Bool>(ns + "collision_check_enabled", retained);
        a.source_pub = create_publisher<std_msgs::msg::String>(ns + "direct_source", retained);
        a.panel_status = create_publisher<std_msgs::msg::String>(ns + "direct_status", 1);
        a.mode_service = create_service<SetBool>(ns + "set_direct_mode",
            [this, index](SetBool::Request::SharedPtr req, SetBool::Response::SharedPtr res) {
                auto &arm = arms_[index];
                if (tool_only_) { res->success=req->data; res->message="当前入口锁定末端直控"; return; }
                if (host_load_ && !ready()) { res->message = "等待 H7 上位机控制许可。"; return; }
                if (external_ && req->data == arm.direct) {
                    res->success = true;
                    res->message = "已处于所选控制模式。";
                    return;
                }
                if (external_ && (reference_sent_ || arm.panel_goal)) {
                    res->message = "请先停止或等待当前动作完成。";
                    return;
                }
                release_vr_gripper(arm);
                detach(index, {}, false);
                arm.direct = req->data;
                arm.source = req->data ? "joint" : "plan";
                publish_panel_state(arm);
                res->success = true;
                res->message = "已切换控制模式。";
            });
        a.collision_service = create_service<SetBool>(ns + "set_collision_check",
            [](SetBool::Request::SharedPtr req, SetBool::Response::SharedPtr res) {
                res->success = req->data;
                res->message = "双臂共享碰撞检查始终开启。";
            });
        a.source_service = create_service<SelectSource>(ns + "select_direct_source",
            [this, index](SelectSource::Request::SharedPtr req, SelectSource::Response::SharedPtr res) {
                if (tool_only_) { res->success=req->source=="tool"; res->message="当前入口锁定末端直控"; return; }
                if (req->source != "joint" && req->source != "tool" && req->source != "grasp" && req->source != "plan") {
                    res->message = "未知控制源。";
                    return;
                }
                if (host_load_ && !ready()) { res->message = "等待 H7 上位机控制许可。"; return; }
                if (external_ && arms_[index].panel_goal) {
                    res->message = "请先停止或等待当前动作完成。";
                    return;
                }
                auto &arm = arms_[index];
                release_vr_gripper(arm);
                detach(index, {}, false);
                arm.source = req->source;
                publish_panel_state(arms_[index]);
                res->success = true;
            });
        a.takeover_sub = create_subscription<std_msgs::msg::Empty>(ns + "manual_takeover", 1,
            [this, index](std_msgs::msg::Empty::ConstSharedPtr) {
                release_vr_gripper(arms_[index]);
                detach(index, {}, false);
            });
        if (host_load_) {
            a.desktop_lost_sub = create_subscription<std_msgs::msg::Empty>(ns + "desktop_disconnected", 1,
                [this, index](std_msgs::msg::Empty::ConstSharedPtr) {
                    const auto &arm = arms_[index];
                    if (!arm.follow) { grip_goal_.reset(); }
                    if (!arm.follow && !arm.homing && !arm.home_requested &&
                        (arm.panel_tool || arm.panel_goal || arm.target || arm.stored ||
                         (reference_sent_ && !host_posture_motion_))) {
                        detach(index, "桌面连接中断，已停止 GUI 动作。", false, true);
                    }
                });
        }
        a.direct_sub = create_subscription<DirectTarget>(ns + "direct_joint_targets", 1,
            [this, index](DirectTarget::ConstSharedPtr msg) { admit_panel_joints(index, *msg); });
        a.tool_sub = create_subscription<CartesianTarget>(ns + "live_tool_target", 1,
            [this, index](CartesianTarget::ConstSharedPtr msg) {
                auto &arm = arms_[index];
                if (!ready(true) || !arm.direct || arm.source != "tool" || arm.follow || arm.homing ||
                    arm.execution) { return; }
                auto clear_tool_target = [this, &arm]() {
                    if (arm.cancel) { arm.cancel->store(true); }
                    arm.panel_tool.reset();
                    arm.target.reset();
                    arm.solver_collision = false;
                    if (arm.collision_latched && impedance_ && (tool_only_ || !external_)) {
                        arm.collision_latched = false;
                        arm.error.clear();
                    }
                };
                if (!msg->enabled && host_load_) {
                    // The GUI can stop its own timed stream while the arm is moving.
                    if (arm.panel_tool || arm.target || (reference_sent_ && !host_posture_motion_)) {
                        detach(index, {}, false, true);
                    }
                    return;
                }
                if (external_ && !host_position_only_ && !reference_sent_ && !external_still_) { return; }
                if (!msg->enabled) { clear_tool_target(); return; }
                try {
                    const auto stamp = rclcpp::Time(msg->target.header.stamp);
                    const auto age = (now() - stamp).seconds();
                    if (arm.panel_tool && stamp < rclcpp::Time(arm.panel_tool->header.stamp)) { return; }
                    if (host_load_ && age < 0.) { return; }
                    if (!host_load_ && (age < 0. || age * 1000. > runtime_.get<int>("follow.target_timeout_ms"))) {
                        clear_tool_target();
                        return;
                    }
                    if (!std::isfinite(msg->position_tolerance_m) || msg->position_tolerance_m < 0. ||
                        !std::isfinite(msg->orientation_tolerance_rad) || msg->orientation_tolerance_rad < 0.) {
                        throw std::invalid_argument("末端容差无效。");
                    }
                    const Eigen::Isometry3d local = arm.base.inverse() * target_in_world(msg->target, msg->position_only);
                    release_vr_gripper(arm);
                    // One IK step can span several mouse updates. Finish the bounded step;
                    // the next solve reads the latest pose, with no queue of old drag positions.
                    arm.panel_tool = msg->target;
                    arm.panel_tool->header.frame_id = arm.prefix + "base_link";
                    arm.panel_tool->pose = panel::pose_message(local);
                    arm.tool_position_only = msg->position_only;
                    arm.tool_position_tolerance = msg->position_tolerance_m;
                    arm.tool_orientation_tolerance = msg->orientation_tolerance_rad;
                } catch (const std::exception &e) {
                    clear_tool_target();
                    arm.error = e.what();
                }
            });
        a.panel_server = rclcpp_action::create_server<MoveArm>(this, ns + "move_arm",
            [this, index](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveArm::Goal> goal) {
                const auto &arm = arms_[index];
                const bool is_ik = goal->goal_type == MoveArm::Goal::GOAL_COMPUTE_IK ||
                    goal->goal_type == MoveArm::Goal::GOAL_GRASP_IK;
                if (tool_only_) { return rclcpp_action::GoalResponse::REJECT; }
                if (impedance_ && (goal->goal_type == MoveArm::Goal::GOAL_APPLY_PLAN_END ||
                    (cargo_offset_ && (goal->goal_type == MoveArm::Goal::GOAL_PLAN_GRASP ||
                                       goal->goal_type == MoveArm::Goal::GOAL_GRASP_IK)))) {
                    return rclcpp_action::GoalResponse::REJECT;
                }
                if (!ready() || arm.panel_goal || arm.homing || arm.execution || arm.worker.valid() ||
                    (host_load_ && arm.follow) ||
                    goal->goal_type > MoveArm::Goal::GOAL_GRASP_IK ||
                    (goal->execute_after_planning && goal->goal_type != MoveArm::Goal::GOAL_NAMED_STATE &&
                     goal->goal_type != MoveArm::Goal::GOAL_JOINT_POSITIONS) ||
                    (external_ && (goal->goal_type == MoveArm::Goal::GOAL_APPLY_PLAN_END ||
                     (goal->execute_after_planning && reference_sent_) ||
                     (goal->goal_type == MoveArm::Goal::GOAL_EXECUTE_PLAN && (!ready_for_reference_start() || reference_sent_)))) ||
                    (arm.direct && !is_ik && !(external_ && goal->execute_after_planning) &&
                     goal->goal_type != MoveArm::Goal::GOAL_CLEAR_PLAN &&
                     goal->goal_type != MoveArm::Goal::GOAL_APPLY_PLAN_END)) {
                    return rclcpp_action::GoalResponse::REJECT;
                }
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [](const std::shared_ptr<PanelGoal>) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this, index](const std::shared_ptr<PanelGoal> handle) { start_panel_goal(index, handle); });
        publish_panel_state(a);
    }

    void publish_panel_state(const Arm &a)
    {
        std_msgs::msg::Bool flag;
        flag.data = ready(true); a.ready_pub->publish(flag);
        flag.data = a.direct && !a.homing && !a.execution && !a.instant && !(external_ && a.panel_goal); a.mode_pub->publish(flag);
        flag.data = a.stored.has_value(); a.plan_pub->publish(flag);
        flag.data = true; a.collision_pub->publish(flag);
        std_msgs::msg::String status;
        status.data = a.source; a.source_pub->publish(status);
        if (a.direct && !a.error.empty() && !a.panel_goal) {
            status.data = a.error;
            a.panel_status->publish(status);
        }
    }

    /** Publish the planned TCP polyline and endpoint in RViz's native marker display. */
    void publish_paths()
    {
        visualization_msgs::msg::MarkerArray message;
        for (int index = 0; index < kArmCount; ++index) {
            const auto &a = arms_[index];
            path_visible_[index] = a.stored.has_value();
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "world";
            marker.ns = "planned_tcp";
            marker.id = index * 2;
            marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            marker.action = a.stored ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
            marker.pose.orientation.w = 1.;
            marker.scale.x = .008;
            marker.color.set__r(.94f).set__g(.61f).set__b(.18f).set__a(.9f);
            if (a.stored) {
                for (const auto &sample : a.stored->samples) {
                    marker.points.push_back(panel::pose_message(a.base * a.chain->forward(sample.position)).position);
                }
            }
            message.markers.push_back(marker);
            marker.id += 1;
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.points.clear();
            marker.scale.set__x(.024).set__y(.024).set__z(.024);
            if (a.stored) { marker.pose = panel::pose_message(a.base * a.chain->forward(a.stored->samples.back().position)); }
            message.markers.push_back(marker);
        }
        paths_->publish(message);
    }

    /** Animate the verified plan with the same mesh resources as Live Robot. */
    void publish_ghost()
    {
        if (!rclcpp::ok() || !feedback_valid_ || visuals_.empty()) { return; }
        using Marker = visualization_msgs::msg::Marker;
        visualization_msgs::msg::MarkerArray message;
        const bool active = arms_.front().stored.has_value();
        if (!active) {
            if (ghost_visible_) {
                Marker marker;
                marker.action = Marker::DELETEALL;
                message.markers.push_back(marker);
                ghost_pub_->publish(message);
            }
            ghost_visible_ = false;
            return;
        }
        auto snapshot = measured();
        for (const auto &a : arms_) {
            if (!a.stored) { continue; }
            const auto &samples = a.stored->samples;
            const double elapsed = std::chrono::duration<double>(Clock::now() - a.preview_start).count();
            const double phase = std::min(samples.back().time, std::fmod(elapsed, samples.back().time + .5));
            const auto upper = std::lower_bound(samples.begin(), samples.end(), phase,
                [](const auto &sample, double value) { return sample.time < value; });
            const auto &sample = upper != samples.end() ? *upper : samples.back();
            for (int i = 0; i < 7; ++i) { snapshot.at(a.chain->names()[i]) = sample.position[i]; }
        }
        std::map<std::string, Eigen::Isometry3d> frames;
        try { frames = scene_.link_poses(snapshot); }
        catch (const std::invalid_argument &) { return; }
        for (std::size_t i = 0; i < visuals_.size(); ++i) {
            const auto &visual = visuals_[i];
            const auto &arm = arms_.front();
            Marker marker;
            marker.header.frame_id = "world";
            marker.ns = "planned_robot";
            marker.id = static_cast<int>(i);
            marker.type = Marker::MESH_RESOURCE;
            marker.action = arm.stored ? Marker::ADD : Marker::DELETE;
            marker.pose = panel::pose_message(frames.at(visual.link) * visual.origin);
            marker.scale.set__x(visual.scale.x).set__y(visual.scale.y).set__z(visual.scale.z);
            marker.color.set__r(.28f).set__g(.71f).set__b(.93f).set__a(.45f);
            marker.mesh_resource = visual.mesh;
            message.markers.push_back(std::move(marker));
        }
        ghost_pub_->publish(message);
        ghost_visible_ = true;
    }

    void invalidate_panel_paths()
    {
        for (auto &a : arms_) {
            a.stored.reset();
            if (a.panel_goal && a.panel_work && a.worker.valid()) {
                a.cancel->store(true);
                MoveArm::Result failure;
                failure.message = "目标或碰撞场景变化，请重新规划。";
                finish_panel(a, failure);
            }
        }
        publish_paths();
    }

    void admit_panel_joints(int index, const DirectTarget &request)
    {
        auto &a = arms_[index];
        if (tool_only_ || !ready() || !a.direct || a.homing || a.execution || a.panel_goal ||
            request.joints.name.size() != 7 ||
            request.joints.position.size() != 7 || (request.source != "joint" && request.source != a.source)) { return; }
        if (!request.contact_link.empty() && (request.source != "grasp" || request.contact_link != a.prefix + "tool0")) { return; }
        if (external_) {
            const double age = (now() - rclcpp::Time(request.joints.header.stamp)).seconds();
            if ((!host_position_only_ && !reference_sent_ && !external_still_) || age < 0. || age > .15) { return; }
        }
        Joints target;
        for (int i = 0; i < 7; ++i) {
            const auto name = a.chain->names()[i];
            const auto it = std::find(request.joints.name.begin(), request.joints.name.end(), name);
            if (it == request.joints.name.end()) { return; }
            target[i] = request.joints.position[it - request.joints.name.begin()];
            if (!std::isfinite(target[i]) || target[i] < a.chain->lower()[i] || target[i] > a.chain->upper()[i]) { return; }
        }
        release_vr_gripper(a);
        if (request.source == "joint" && (a.follow || a.source != "joint")) { detach(index, {}, false); }
        a.source = request.source;
        a.panel_contact = !request.contact_link.empty();
        a.target = target;
        a.stored.reset();
        a.error.clear();
        a.collision_latched = false;
    }

    void finish_panel(Arm &a, const MoveArm::Result &result)
    {
        auto handle = std::move(a.panel_goal);
        if (!handle || !rclcpp::ok()) { return; }
        const auto reply = std::make_shared<MoveArm::Result>(result);
        if (handle->is_canceling()) { handle->canceled(reply); }
        else if (result.success) { handle->succeed(reply); }
        else { handle->abort(reply); }
    }

    void start_panel_goal(int index, const std::shared_ptr<PanelGoal> &handle)
    {
        auto &a = arms_[index];
        a.refreshed_start = false;
        MoveArm::Goal goal = *handle->get_goal();
        try {
            if (external_ || (impedance_ && speed_scale_ < 1.0)) {
                // Both preview and playback use the same bound selected by the transport launch.
                if (std::isfinite(goal.velocity_scale) && goal.velocity_scale >= 0.) {
                    goal.velocity_scale = goal.velocity_scale == 0. ? speed_scale_ : std::min(speed_scale_, goal.velocity_scale);
                }
                if (std::isfinite(goal.acceleration_scale) && goal.acceleration_scale >= 0.) {
                    goal.acceleration_scale = goal.acceleration_scale == 0.
                        ? speed_scale_ : std::min(speed_scale_, goal.acceleration_scale);
                }
            }
            const bool grasp = goal.goal_type == MoveArm::Goal::GOAL_PLAN_GRASP || goal.goal_type == MoveArm::Goal::GOAL_GRASP_IK;
            if (goal.goal_type == MoveArm::Goal::GOAL_POSE || goal.goal_type == MoveArm::Goal::GOAL_COMPUTE_IK || grasp) {
                if (!goal.end_effector_link.empty() && goal.end_effector_link != a.prefix + "tool0") {
                    throw std::invalid_argument("请求不属于此手臂的 tool0。");
                }
                const auto world = target_in_world(goal.target_pose, goal.position_only && !grasp);
                if (grasp) { update_energy(world); }
                goal.target_pose.pose = panel::pose_message(a.base.inverse() * world);
                goal.target_pose.header.frame_id = a.prefix + "base_link";
            }
            a.panel_goal = handle;
            if (goal.goal_type == MoveArm::Goal::GOAL_CLEAR_PLAN) {
                a.stored.reset();
                publish_paths();
                MoveArm::Result result;
                result.success = true;
                result.message = "已清除规划。";
                finish_panel(a, result);
                return;
            }
            if (goal.goal_type == MoveArm::Goal::GOAL_EXECUTE_PLAN || goal.goal_type == MoveArm::Goal::GOAL_APPLY_PLAN_END) {
                if (!a.stored) { throw std::runtime_error("没有可执行的规划。"); }
                release_vr_gripper(a);
                auto saved = std::move(*a.stored);
                a.stored.reset();
                publish_paths();
                clear_work(a);
                a.follow = false;
                if (goal.goal_type == MoveArm::Goal::GOAL_APPLY_PLAN_END) {
                    if ((measured_arm(a) - saved.samples.front().position).cwiseAbs().maxCoeff() >
                            runtime_.get<double>("motion.plan_start_tolerance_rad")) {
                        throw std::runtime_error("关节已离开旧规划起点，请重新规划。");
                    }
                    a.instant = saved.samples.back().position;
                    a.panel_contact = std::isfinite(saved.contact_from_s);
                } else { start_execution(index, saved); }
                return;
            }
            const bool compute_only = goal.goal_type == MoveArm::Goal::GOAL_COMPUTE_IK ||
                goal.goal_type == MoveArm::Goal::GOAL_GRASP_IK;
            if (!compute_only) {
                clear_work(a);
                a.stored.reset();
                a.follow = false;
                publish_paths();
            }
            auto state = compute_only ? measured() : planning_start(a);
            if (goal.execute_after_planning) { release_vr_gripper(a); }
            if (!compute_only) { a.planned_panel_request = goal; }
            launch_panel_plan(a, goal, std::move(state));
        } catch (const std::exception &e) {
            if (!a.panel_goal) { a.panel_goal = handle; }
            MoveArm::Result failure;
            failure.message = e.what();
            finish_panel(a, failure);
        }
    }

    /** Run the resolved request using one fresh scene and preserve the outer action owner. */
    void launch_panel_plan(Arm &a, const MoveArm::Goal &goal, Snapshot state)
    {
        a.cancel = std::make_shared<std::atomic_bool>(false);
        a.panel_work = true;
        auto feedback = std::make_shared<MoveArm::Feedback>();
        feedback->stage = "独立规划器";
        a.panel_goal->publish_feedback(feedback);
        a.worker = std::async(std::launch::async,
            [scene=a.worker_scene, policy=YAML::Clone(planner_policy_), runtime=YAML::Clone(panel_runtime_),
             state=std::move(state), objects=YAML::Clone(obstacles_), energy=energy_pose_, cargo=cargo_offset_, simulate=impedance_, side=a.side,
             mesh=energy_mesh_, scale=runtime_.get<double>("energy.mesh_scale"), goal, cancel=a.cancel]() {
                WorkResult result;
                try {
                    if (energy) { scene->set_energy(mesh, *energy, scale, cargo, simulate); } else { scene->clear_energy(); }
                    result.panel_outcome = panel::solve(*scene, policy, runtime, state, objects, side, goal, [&]() {
                        if (cancel->load()) { throw std::runtime_error("规划已取消。"); }
                    });
                } catch (const std::exception &e) { result.error = e.what(); }
                return result;
            });
    }
