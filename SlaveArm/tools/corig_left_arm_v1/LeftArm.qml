import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    color: "#111a24"
    implicitWidth: 1136
    implicitHeight: 968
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
        if (action === "axis_target") {
            var target = rows.itemAt(joint).targetText.trim()
            if (!target.length || !isFinite(Number(target))) { errorText = "请填写该电机的目标角度，单位rad。"; return }
            args.joint = joint; args.value = Number(target)
        }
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
        if (action === "home") {
            for (var i = 0; i < homeFields.count; ++i) {
                var field = homeFields.itemAt(i)
                var text = field.valueText.trim()
                var value = Number(text)
                if (!text.length || !isFinite(value) || value <= 0 || (i >= 7 && Math.floor(value) !== value)) {
                    errorText = "请填写全部归零参数；时间为正整数毫秒。"; return
                }
                args[field.fieldName] = value
            }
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
    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 20
        spacing: 14
        RowLayout {
            Layout.fillWidth: true
            ColumnLayout {
                spacing: 4
                Label { text: "左从臂 · 电机测试与夹爪测试"; color: "#eff7ff"; font.pixelSize: 23; font.bold: true }
                Txt { text: "CoRig → 泰山派串口/TCP/网页服务 → H7    /    单电机角度 rad；无仿真与逆解"; color: "#849fb5" }
            }
            Item { Layout.fillWidth: true }
            Button { text: "停止并保持"; objectName: "leftArm.stop"; enabled: !!s.connected; onClicked: root.call("stop"); palette.buttonText: "#ffb4ab"; font.bold: true }
        }
        RowLayout {
            spacing: 8
            Txt { text: "泰山派 IPv4" }
            Entry { id: host; objectName: "leftArm.host"; text: "10.42.0.1"; placeholderText: "热点固定地址"; Layout.preferredWidth: 190 }
            Entry { id: port; text: "18791"; objectName: "leftArm.port"; Layout.preferredWidth: 75 }
            Button { text: s.connecting ? "连接中…" : "连接"; enabled: !s.connecting && !s.connected; onClicked: bridge.action("connect", {host: host.text, port: Number(port.text)}) }
            Button { text: "断开"; enabled: !!s.connected || !!s.connecting; onClicked: bridge.action("disconnect", {}) }
            Item { Layout.fillWidth: true }
            Txt { text: "TCP " + (s.connected ? "已连接" : "未连接"); color: s.connected ? "#69d7b3" : "#8ca0b3" }
            Txt { text: "USB " + (t.usb_feedback_live ? "反馈有效" : "无有效反馈"); color: t.usb_feedback_live ? "#69d7b3" : "#8ca0b3" }
            Txt { text: "SW2 " + ((f.flags & 1) ? "已许可" : "未许可"); color: (f.flags & 1) ? "#69d7b3" : "#d5b681" }
        }
        Rectangle { Layout.fillWidth: true; height: 1; color: "#2c4050" }
        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 22
            ColumnLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                spacing: 10
                RowLayout {
                    Label { text: "电机独立角度测试"; color: "#edf5fc"; font.pixelSize: 17; font.bold: true }
                    Item { Layout.fillWidth: true }
                    Button {
                        text: "用当前反馈填入"; enabled: !!s.feedback
                        onClicked: {
                            // 只填入有真实反馈的电机；Yaw未安装不阻塞其余行。
                            for (var i=0; i<8; ++i) {
                                var q = i===7 ? root.f.grip_drive_rad : root.item("position", i)
                                if (typeof q === "number" && isFinite(q)) rows.itemAt(i).targetText = q.toFixed(6)
                            }
                        }
                    }
                }
                RowLayout {
                    Txt { text: "轴"; Layout.preferredWidth: 55 }
                    Txt { text: "目标 rad"; Layout.preferredWidth: 105 }
                    Txt { text: "反馈 rad"; Layout.preferredWidth: 105; horizontalAlignment: Text.AlignRight }
                    Txt { text: "已下发 rad"; Layout.preferredWidth: 120; horizontalAlignment: Text.AlignRight }
                    Txt { text: "单轴发送 / 电机零点"; Layout.fillWidth: true; horizontalAlignment: Text.AlignRight }
                }
                Repeater {
                    id: rows
                    model: 8
                    RowLayout {
                        required property int index
                        property alias targetText: targetInput.text
                        Layout.fillWidth: true
                        spacing: 8
                        Txt { text: root.names[index]; Layout.preferredWidth: 55 }
                        Entry { id: targetInput; objectName: "leftArm.target."+index; placeholderText: index===0 ? "未安装" : "待输入"; enabled: index!==0; Layout.preferredWidth: 105 }
                        // 左侧八台电机均读取H7换算后的驱动角，Opening仅在中间夹爪面板显示。
                        Value { objectName: "leftArm.feedback." + index; text: root.fmt(index===7 ? root.f.grip_drive_rad : root.item("position", index)); Layout.preferredWidth: 105 }
                        Value { objectName: "leftArm.appliedTarget." + index; text: root.fmt(index===7 ? root.f.grip_drive_target_rad : root.item("applied_target", index)); Layout.preferredWidth: 120 }
                        Button {
                            text: "发送"; objectName: "leftArm.sendAxis." + index
                            Layout.preferredWidth: 60; enabled: !!s.connected && index!==0
                            onClicked: root.call("axis_target", index)
                        }
                        Button {
                            text: "设为零点"; objectName: "leftArm.setZero." + index
                            Layout.fillWidth: true; enabled: !!s.connected && index!==0
                            ToolTip.visible: hovered
                            ToolTip.text: "电机内部标零，会改变本轴角度基准"
                            onClicked: bridge.action("command", {action: "set_zero", joint: index})
                        }
                    }
                }
                Txt { text: "Yaw未安装。每行单独发送；新请求会取消其他轴旧终点并减速保持。Roll3/grip在此独立运动，不保持夹爪开合关系。目标、反馈、已下发均为H7换算后的rad。"; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 12; color: "#849fb5" }
                Item { Layout.fillHeight: true }
                Txt { text: "请求 #" + (s.request_id || "—") + "    单轴调试"; color: "#8ea8bc" }
                Txt { text: "H7动作 #" + (f.h7_request_id || "—") + "    " + ((f.flags & 32) ? "已接受" : "未接受") + " / " + ((f.flags & 64) ? "当前目标已到达" : "完成待确认"); color: "#8ea8bc" }
            }
            Rectangle { width: 1; Layout.fillHeight: true; color: "#2c4050" }
            ScrollView {
                id: gripperScroll
                Layout.preferredWidth: 345
                Layout.fillHeight: true
                Layout.minimumHeight: 0
                clip: true
                contentWidth: availableWidth
                ColumnLayout {
                    width: gripperScroll.availableWidth
                    spacing: 10
                Label { text: "夹爪测试 · Roll3/grip联动"; color: "#edf5fc"; font.pixelSize: 17; font.bold: true }
                Txt { text: "仅本区执行Roll3/grip联动。请先填写归零参数并点击自动归零，完成后使用Opening。归零参数运行期间有效，不写入Flash。"; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 12; color: "#849fb5" }
                RowLayout {
                    Txt { text: "联动Roll3 rad" }
                    Entry { id: coupledRoll; objectName: "leftArm.coupledRoll"; placeholderText: "目标角度"; Layout.fillWidth: true }
                    Button { text: "发送"; objectName: "leftArm.sendCoupledRoll"; enabled: !!s.connected; onClicked: root.call("coupled_roll") }
                }
                RowLayout {
                    Txt { text: "Opening 0～1" }
                    Entry { id: openingTarget; objectName: "leftArm.openingTarget"; placeholderText: "闭合0 / 全开1"; Layout.fillWidth: true }
                    Button { text: "发送开度"; objectName: "leftArm.sendOpening"; enabled: !!s.connected; onClicked: root.call("opening") }
                }
                RowLayout {
                    Txt { text: "反馈 / 已下发" }
                    Value { objectName: "leftArm.openingFeedback"; text: root.fmt(root.item("position",7)); Layout.fillWidth: true }
                    Value { objectName: "leftArm.openingApplied"; text: root.fmt(root.item("applied_target",7)); Layout.fillWidth: true }
                }
                Label { text: "自动归零调试参数"; color: "#edf5fc"; font.pixelSize: 15; font.bold: true }
                Repeater {
                    id: homeFields
                    model: [
                        { key: "home_speed_rad_s", label: "寻零速度 rad/s" },
                        { key: "home_acceleration_rad_s2", label: "寻零加速度 rad/s²" },
                        { key: "grip_torque_limit_nm", label: "夹持力矩差 N·m" },
                        { key: "contact_torque_nm", label: "接触力矩 N·m" },
                        { key: "contact_speed_rad_s", label: "停转阈值 rad/s" },
                        { key: "home_max_travel_rad", label: "最大行程 rad" },
                        { key: "level_speed_rad_s", label: "回水平速度 rad/s" },
                        { key: "contact_duration_ms", label: "接触持续 ms" },
                        { key: "home_timeout_ms", label: "归零总超时 ms" }
                    ]
                    RowLayout {
                        required property var modelData
                        property string fieldName: modelData.key
                        property alias valueText: homeValue.text
                        Layout.fillWidth: true
                        Txt { text: modelData.label; Layout.preferredWidth: 140 }
                        Entry { id: homeValue; objectName: "leftArm.home." + modelData.key; placeholderText: "待填写"; Layout.fillWidth: true }
                    }
                }
                Button { text: "自动归零"; objectName: "leftArm.home"; Layout.fillWidth: true; enabled: !!s.connected; onClicked: root.call("home") }
                Txt { text: "需先烧录本轮固件；确认参数和实际机构。顶部停止按钮可取消动作。"; Layout.fillWidth: true; wrapMode: Text.Wrap; color: "#849fb5"; font.pixelSize: 12 }
                GridLayout {
                    columns: 2
                    Layout.fillWidth: true
                    Txt { text: "闭合基准 rad" }
                    Value { text: root.fmt(f.closed_coordinate_rad); Layout.fillWidth: true }
                    // 临时归零诊断：定位接触判定故障后移除。
                    Txt { text: "闭合方向力矩 N·m" }
                    Value { text: root.fmt(f.home_closing_torque_nm); Layout.fillWidth: true }
                    Txt { text: "开合相对速度 rad/s" }
                    Value { text: root.fmt(f.home_relative_speed_rad_s); Layout.fillWidth: true }
                    Txt { text: "接触持续 ms" }
                    Value { text: root.fmt(f.home_contact_elapsed_ms, 0); Layout.fillWidth: true }
                    Txt { text: "力矩 / 速度 / 计时" }
                    Value { text: typeof f.home_contact_flags === "number" && (f.home_contact_flags & 8) ? ((f.home_contact_flags & 1) ? "满足" : "未满足") + " / " + ((f.home_contact_flags & 2) ? "满足" : "未满足") + " / " + ((f.home_contact_flags & 4) ? "进行中" : "未开始") : "—"; Layout.fillWidth: true }
                }

                Txt { text: "H7：" + (root.phases[f.phase] || "—"); color: "#9db2c5"; wrapMode: Text.Wrap; Layout.fillWidth: true }
                }
            }
        }
        Label { text: root.errorText || s.message || "未连接；先运行工程，再连接泰山派"; color: root.errorText ? "#ffb4ab" : "#a9bfd1"; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 13 }
        Txt { text: "曲线与记录在右侧独立视图；记录保留控制侧反馈、目标、夹爪观测、状态和设备时间。真实动作与停止效果仍需台架验证。"; font.pixelSize: 12; color: "#6f899e"; wrapMode: Text.Wrap; Layout.fillWidth: true }
    }
}
