import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Dialogs

Rectangle {
    id: root
    required property var bridge
    color: "#111a24"
    implicitWidth: 960
    implicitHeight: 984
    readonly property var status: bridge.state && bridge.state.state ? (bridge.state.state.script_state || {}) : ({})
    readonly property var feedback: status.feedback || ({})
    readonly property var groups: ["pitch", "roll35_p2_1rad", "roll70_p2_1rad", "roll105_p2_1rad",
                                  "roll2_p3_pos_1p4", "roll2_p3_neg_1p4"]
    readonly property bool matches: experiment.group === groups[groupBox.currentIndex] && experiment.series === roundBox.value
    readonly property var experiment: status.sampling || ({})
    readonly property var motion: (status.transport && status.transport.ros_motion) || ({})
    readonly property bool busy: ["positioning", "planning", "running", "homing", "fitting"].indexOf(experiment.phase) >= 0
    readonly property var transport: status.transport || ({})
    readonly property bool preparingAllowed: confirmWorkspace.checked && root.dataReady && transport.ros_ready === true && !root.busy
    readonly property bool resetHold: transport.can_reset_hold === true && !root.busy
    readonly property var names: ["Yaw", "Pitch1", "Roll1", "Pitch2", "Roll2", "Pitch3", "Roll3"]
    readonly property bool dataReady: !!(status.transport && status.transport.usb_feedback_live)
                                      && !!feedback.sample_fresh
                                      && (feedback.motion_feedback_mask & 127) === 127
    function fmt(value, digits) {
        return typeof value === "number" && isFinite(value) ? value.toFixed(digits === undefined ? 3 : digits) : "—"
    }
    function selectedPath(url) {
        var file = decodeURIComponent(url.toString())
        if (file.startsWith("file:///") && file.charAt(9) === ":") return file.slice(8)
        if (file.startsWith("file://")) return file.slice(7)
        return file
    }
    component Header: Label { color: "#edf5fc"; font.bold: true; font.pixelSize: 21 }
    component Caption: Label { color: "#bacbdd"; font.pixelSize: 15 }
    component Rule: Rectangle { color: "#2c4050"; Layout.fillWidth: true; height: 1 }
    FileDialog {
        id: saveFit
        title: "导出本轮所有已保存的双向样本"
        fileMode: FileDialog.SaveFile
        nameFilters: ["重补采样 (*.json)"]
        defaultSuffix: "json"
        onAccepted: bridge.action("export_samples", {path: root.selectedPath(selectedFile), series: roundBox.value})
    }
    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 24
        spacing: 18
        Header { text: "Pitch1 / Roll1 / Roll2 重补薄弱区采样" }
        RowLayout {
            Caption { text: "空夹工况" }
            ComboBox {
                id: groupBox
                objectName: "gravity.group"
                enabled: !root.busy
                model: ["Pitch1 扫角 · Pitch2 120°", "Roll1 双侧 · Pitch1 35° / Pitch2 1 rad",
                        "Roll1 双侧 · Pitch1 70° / Pitch2 1 rad", "Roll1 双侧 · Pitch1 105° / Pitch2 1 rad",
                        "Roll2 双侧 · Pitch3 +1.4 rad", "Roll2 双侧 · Pitch3 −1.4 rad"]
                Layout.fillWidth: true
            }
            Caption { text: "轮次" }
            SpinBox { id: roundBox; objectName: "gravity.series"; from: 1; to: 99; value: 1; enabled: !root.busy }
        }
        Caption {
            Layout.fillWidth: true; wrapMode: Text.Wrap
            text: groupBox.currentIndex === 0 ? "Pitch1 目标（°）   30、35、40、70、80、90、100、110、120"
                : (root.groups[groupBox.currentIndex] || "").startsWith("roll2_")
                  ? "Pitch1、Pitch2 固定 1.4 rad。Roll2 目标（°）   0、±15、±30、±60、±90、±120、±150、−159、+165"
                  : "Roll1 目标（°）   ±30、±60、±90、±120、±150、−165、+159"
        }
        RowLayout {
            Layout.fillWidth: true
            Caption { text: "实机反馈" }
            Caption {
                objectName: "gravity.dataQuality"
                text: root.dataReady ? "七轴速度和力矩有效" : "等待七轴有效速度和力矩"
                color: root.dataReady ? "#69d7b3" : "#8ca0b3"
            }
            Item { Layout.fillWidth: true }
            Caption { text: "夹爪开度 " + root.fmt(feedback.position ? feedback.position[7] : undefined) }
        }
        Caption {
            objectName: "gravity.plannerStatus"
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            text: transport.ros_ready ? "ROS 已就绪，H7 已确认保持"
                  : (transport.ros_ready_reason || (transport.ros_planning ? "等待 ROS 规划状态"
                                                    : "请启动 ROS 实机规划并连接泰山派"))
        }
        Rule {}
        CheckBox {
            id: confirmWorkspace
            objectName: "gravity.confirmWorkspace"
            text: "已确认空夹、台架和活动空间，允许移动到所选工况"
        }
        RowLayout {
            Layout.fillWidth: true
            Button {
                text: "机械臂回零位"
                objectName: "gravity.armHome"
                enabled: root.preparingAllowed
                onClicked: bridge.action("arm_home", {confirmed: confirmWorkspace.checked})
            }
            Button {
                text: "准备自动采样"
                objectName: "gravity.prepareSampling"
                enabled: root.preparingAllowed
                onClicked: bridge.action("prepare_sampling", {confirmed: confirmWorkspace.checked, group: root.groups[groupBox.currentIndex], series: roundBox.value})
            }
            Button {
                text: experiment.phase === "suspended" ? "继续采样" : "开始自动采样"
                objectName: "gravity.startSampling"
                enabled: root.preparingAllowed && root.matches && (experiment.phase === "ready" ||
                         (experiment.phase === "suspended" && status.transport.ros_ready))
                onClicked: bridge.action(experiment.phase === "suspended" ? "resume_sampling" : "start_sampling",
                                         {confirmed: confirmWorkspace.checked})
            }
            Button {
                text: root.resetHold ? "重新确认保持" : "停止"
                objectName: "gravity.cancelSampling"
                enabled: root.resetHold || root.busy || experiment.phase === "ready" || experiment.phase === "suspended"
                onClicked: root.resetHold ? bridge.action("command", {action: "confirm_hold"})
                                          : bridge.action("cancel_sampling", {})
            }
        }
        Caption {
            objectName: "gravity.samplingStatus"
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            text: (root.busy && motion.phase === "waiting" ? motion.message :
                   (experiment.message || "选择工况与轮次。路线按当前实测开度检查，可使用任意有效开度。"))
                + (experiment.poses !== undefined ? "    已保存 " + (experiment.done || 0) + " / " + experiment.poses : "")
        }
        Caption {
            objectName: "gravity.poseWarning"
            Layout.fillWidth: true; wrapMode: Text.Wrap
            text: [experiment.setup_warning ? "准备姿态：" + experiment.setup_warning : "",
                   experiment.start_warning ? "起点变化：" + experiment.start_warning : "",
                   experiment.sample_warning ? "停稳采样：" + experiment.sample_warning : ""].filter(Boolean).join("；")
            visible: text.length > 0
            color: "#e6ba83"
        }
        Caption {
            Layout.fillWidth: true; wrapMode: Text.Wrap
            visible: !!(experiment.skipped && Object.keys(experiment.skipped).length)
            text: "本组跳过   " + Object.keys(experiment.skipped || {}).map(function(deg) {
                return deg + "°（" + experiment.skipped[deg] + "）"
            }).join("、")
            color: "#e6ba83"
        }
        Rule {}
        Header { text: "最近完成的双向样本" }
        Caption {
            Layout.fillWidth: true; wrapMode: Text.Wrap
            text: experiment.last ? ("目标 " + experiment.last.angle + "°    重补残差 "
                + root.fmt(experiment.last.residual_nm) + " N·m    方向半差 "
                + root.fmt(experiment.last.half_difference_nm) + " N·m") : "等待正、反向停稳窗口"
        }
        Caption {
            Layout.fillWidth: true; wrapMode: Text.Wrap
            text: "残差取两个方向的平均，每个方向使用同帧的实测力矩减去 H7 重补。正负号遵循该关节坐标。"
        }
        Rule {}
        Button { text: "导出本轮已存样本"; objectName: "gravity.exportSamples"; enabled: !root.busy; onClicked: saveFit.open() }
        Caption { Layout.fillWidth: true; wrapMode: Text.Wrap; text: status.export_message || "每完成一对就自动保存。中断后选同一工况和轮次重新准备，可接着采。" }
        Item { Layout.fillHeight: true }
    }
}
