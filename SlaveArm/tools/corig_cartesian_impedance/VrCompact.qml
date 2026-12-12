import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    readonly property var status: (bridge.state || {}).state || ({})
    readonly property var arm: status.right || ({})
    readonly property var modes: ({uncalibrated: "待校准", detached: "已脱离",
        following: "跟随中", homing: "回位校准中", planning: "执行规划", error: "异常"})
    color: "#172632"
    radius: 6

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 16
        anchors.rightMargin: 16
        spacing: 18
        Label { text: "单臂 VR"; color: "#eef5f8"; font.bold: true }
        Label {
            text: root.status.ros_connected ? "ROS 已连接" : "ROS 未连接"
            color: root.status.ros_connected ? "#75daad" : "#f1b56d"
        }
        Label {
            text: root.status.hand_valid ? "追踪有效" : "等待右手柄"
            color: root.status.hand_valid ? "#75daad" : "#b3c5d1"
        }
        Label { text: root.modes[root.arm.state] || "等待状态"; color: "#f1b56d" }
        Label {
            visible: !!root.arm.gripper_locked || !!root.arm.gripper_pickup
            text: root.arm.gripper_locked ? "夹爪已锁定" : "扳机待对齐"
            color: "#f1b56d"
        }
        Label {
            Layout.fillWidth: true
            elide: Text.ElideRight
            text: root.status.error || root.arm.reason || "系统键校准 · Grip 跟随 · 触摸板按压锁定夹爪"
            color: "#b3c5d1"
        }
    }
}
