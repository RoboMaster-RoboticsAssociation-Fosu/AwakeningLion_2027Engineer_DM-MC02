import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    color: "#111a24"
    implicitWidth: 936
    implicitHeight: 984
    readonly property var s: bridge.state && bridge.state.state ? (bridge.state.state.script_state || {}) : ({})
    readonly property var f: s.feedback || ({})
    readonly property var t: s.transport || ({})
    property string errorText: ""
    readonly property var names: ["Yaw", "Pitch1", "Roll1", "Pitch2", "Roll2", "Pitch3", "Roll3", "grip"]
    readonly property var phases: ["待机", "运动中", "闭合寻零", "回水平", "减速停止", "已完成", "失败"]
    function fmt(value, digits) { return typeof value === "number" && isFinite(value) ? value.toFixed(digits === undefined ? 3 : digits) : "—" }
    function item(field, index) { return f[field] && f[field].length > index ? f[field][index] : undefined }
    function call(action, joint) {
        errorText = ""
        var args = {action: action}
        if (action === "coupled_roll") {
            var roll = coupledRoll.text.trim()
            if (!roll.length || !isFinite(Number(roll))) { errorText = "请填写Roll3联动目标角，单位rad。"; return }
            args.value = Number(roll)
        }
        if (action === "opening") {
            var value = openingTarget.text.trim()
            if (!value.length || !isFinite(Number(value)) || Number(value)<0 || Number(value)>1) {
                errorText = "请填写0～1的Opening目标。"; return
            }
            args.opening = Number(value)
        }
        bridge.action("command", args)
    }
    component Entry: TextField {
        color: "#e3edf7"
        placeholderTextColor: "#697d91"
        selectByMouse: true
        implicitHeight: 34
        font.pixelSize: 13
        background: Rectangle { color: "#172534"; border.color: parent.activeFocus ? "#52bfd0" : "#304354"; radius: 4 }
    }
    component Txt: Label { color: "#bacbdd"; font.pixelSize: 13 }
    component Value: Label { color: "#edf5fc"; font.pixelSize: 14; font.family: "Consolas"; horizontalAlignment: Text.AlignRight }

    function online(index) {
        var link = root.item("motor_link", index)
        return t.usb_feedback_live && (link === 1 || link === 3 || link === 4)
    }
    function measured(index) {
        if (!root.online(index)) return undefined
        return index === 7 ? f.grip_drive_rad : root.item("position", index)
    }
    component Section: Label { color: "#edf5fc"; font.bold: true; font.pixelSize: 18 }
    component Divider: Rectangle { color: "#2c4050"; Layout.fillWidth: true; height: 1 }
    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 18
        spacing: 9
        RowLayout {
            Section { text: "连接 Pi" }
            Entry { id: host; objectName: "gravity.host"; text: "10.42.0.1"; Layout.preferredWidth: 128 }
            Entry { id: port; objectName: "gravity.port"; text: "18791"; Layout.preferredWidth: 64 }
            Button {
                objectName: "gravity.connect"
                text: s.reconnecting ? "重连中" : (s.connecting ? "连接中" : "连接")
                enabled: !s.connecting && !s.connected && !s.reconnecting
                onClicked: bridge.action("connect", {host: host.text, port: Number(port.text)})
            }
            Button {
                text: "断开"; enabled: !!s.connected || !!s.connecting || !!s.reconnecting
                onClicked: bridge.action("disconnect", {})
            }
            Item { Layout.fillWidth: true }
            Txt {
                text: t.pi_connected === false ? "等待泰山派" : (t.usb_feedback_live ? "H7 在线" : "等待 H7")
                color: t.usb_feedback_live ? "#69d7b3" : "#8ca0b3"
            }
            Button { text: "停止并保持"; objectName: "gravity.stop"; enabled: !!s.connected; onClicked: root.call("stop") }
        }
        Divider {}
        Section { text: "各轴反馈、目标和零点" }
        RowLayout {
            Layout.fillWidth: true
            Txt { text: "轴"; Layout.preferredWidth: 62 }
            Txt { text: "实测 rad"; Layout.fillWidth: true }
            Txt { text: "目标 rad"; Layout.fillWidth: true }
            Txt { text: "速度 rad/s"; Layout.fillWidth: true }
            Txt { text: "力矩 N·m"; Layout.fillWidth: true }
            Txt { text: "零点"; Layout.preferredWidth: 96 }
        }
        Repeater {
            model: root.names
            RowLayout {
                required property int index
                required property string modelData
                Layout.fillWidth: true
                Txt { text: parent.modelData; Layout.preferredWidth: 62 }
                Value { objectName: "gravity.position." + index; text: root.fmt(root.measured(index)); Layout.fillWidth: true; horizontalAlignment: Text.AlignLeft }
                Value { objectName: "gravity.target." + index; text: root.fmt(root.online(index) ? (index === 7 ? f.grip_drive_target_rad : root.item("applied_target", index)) : undefined); Layout.fillWidth: true; horizontalAlignment: Text.AlignLeft }
                Value { objectName: "gravity.velocity." + index; text: root.fmt(root.online(index) ? root.item("velocity_rad_s", index) : undefined); Layout.fillWidth: true; horizontalAlignment: Text.AlignLeft }
                Value { objectName: "gravity.torque." + index; text: root.fmt(root.online(index) ? root.item("feedback_torque_nm", index) : undefined); Layout.fillWidth: true; horizontalAlignment: Text.AlignLeft }
                Button {
                    text: "设零点"; objectName: "gravity.zero." + index; Layout.preferredWidth: 96
                    enabled: !!s.connected && root.online(index)
                    onClicked: { zeroConfirmation.joint = index; zeroConfirmation.open() }
                }
            }
        }
        Dialog {
            id: zeroConfirmation
            property int joint: 0
            title: "确认将 " + root.names[joint] + " 设为零点"
            standardButtons: Dialog.Ok | Dialog.Cancel
            modal: true
            anchors.centerIn: parent
            onAccepted: bridge.action("command", {action: "set_zero", joint: joint})
        }
        Divider {}
        Section { text: "夹爪归零和控制" }
        RowLayout {
            Layout.fillWidth: true
            Txt { text: "Opening 0～1" }
            Entry { id: openingTarget; objectName: "gravity.opening"; placeholderText: "目标"; Layout.preferredWidth: 90 }
            Button { text: "发送开度"; enabled: !!s.connected && (f.flags & 4) !== 0; onClicked: root.call("opening") }
            Value { text: "实测 " + root.fmt(root.item("position", 7)); Layout.fillWidth: true }
            Button { text: "自动归零"; objectName: "gravity.home"; enabled: !!s.connected && (f.flags & 128) !== 0; onClicked: root.call("home") }
        }
        RowLayout {
            Layout.fillWidth: true
            Txt { text: "联动 Roll3 rad" }
            Entry { id: coupledRoll; placeholderText: "目标"; Layout.preferredWidth: 90 }
            Button { text: "发送"; enabled: !!s.connected; onClicked: root.call("coupled_roll") }
            Item { Layout.fillWidth: true }
        }
        Txt { text: "夹爪 " + (root.phases[f.phase] || "—") + (root.s.last_h7_fault ? " / 0x" + root.s.last_h7_fault.code.toString(16).toUpperCase() : "") }
        Divider {}
        RowLayout {
            Section { text: "ROS / RViz" }
            Button {
                text: s.ros_running ? "显示 RViz 窗口" : "启动 ROS 实机规划"; objectName: "gravity.ros"
                onClicked: bridge.action("launch_ros", {host: host.text, port: Number(port.text)})
            }
            Item { Layout.fillWidth: true }
        }
        Txt { text: s.ros_window_message || ""; objectName: "gravity.rosWindowStatus"; visible: !!text; Layout.fillWidth: true; wrapMode: Text.Wrap }
        Txt { text: root.errorText || s.message || "运行工程后，连接 Pi"; Layout.fillWidth: true; wrapMode: Text.Wrap }
        Item { Layout.fillHeight: true }
    }
}
