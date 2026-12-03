import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    readonly property var s: (bridge.state || {}).state || ({})
    readonly property var arm: s.right || ({})
    readonly property var modes: ({uncalibrated: "待校准", detached: "已脱离", following: "跟随中",
                                    homing: "回位校准中", planning: "规划执行中", error: "异常"})
    color: "#172632"
    radius: 8
    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 22
        spacing: 10
        RowLayout {
            Layout.fillWidth: true
            Label { text: "右臂 VR 控制"; color: "#e7f0f5"; font.pixelSize: 23; font.bold: true }
            Item { Layout.fillWidth: true }
            Switch {
                objectName: "right_arm.run"
                text: checked ? "运行中" : "启动控制"
                checked: !!root.s.running
                onClicked: root.bridge.invoke(checked ? "runtime.start" : "runtime.pause", {})
            }
        }
        Label { objectName: "right_arm.ros"; text: root.s.ros_connected ? (root.s.ready ? "ROS 已就绪" : "ROS 已连接，等待控制器") : "ROS 未连接"; color: root.s.ready ? "#75daad" : "#edba82" }
        Label { objectName: "right_arm.hand"; text: root.s.hand_valid ? "右手柄追踪有效" : "等待右手柄输入"; color: root.s.hand_valid ? "#75daad" : "#b3c5d1" }
        Label { objectName: "right_arm.mode"; text: root.modes[root.arm.state] || "等待右臂状态"; color: "#f1b56d"; font.pixelSize: 20 }
        Label {
            Layout.fillWidth: true
            objectName: "right_arm.reason"
            text: root.s.error || root.arm.reason || ""
            visible: text.length > 0
            color: "#edba82"; wrapMode: Text.Wrap
        }
        Item { Layout.fillHeight: true }
        Label { Layout.fillWidth: true; wrapMode: Text.Wrap; color: "#c6d5dd"; text: "长按系统键回位校准，Menu 执行预览目标，按住 Grip 跟随、松开脱离，跟随时用扳机控制夹爪。" }
    }
}
