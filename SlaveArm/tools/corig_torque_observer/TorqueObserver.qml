import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    implicitWidth: 1200
    implicitHeight: 824
    color: "#111820"

    readonly property var state: bridge.state && bridge.state.state ? (bridge.state.state.script_state || {}) : ({})
    readonly property var sample: state.sample || null
    readonly property var names: ["Yaw", "Pitch1", "Roll1", "Pitch2", "Roll2", "Pitch3", "Roll3", "夹爪驱动"]
    readonly property var sources: ["闭环", "重力", "摩擦", "惯量"]
    property int selection: 15
    // The operator's draft belongs to the panel. Telemetry updates only the reported combination.
    readonly property string applyReason: {
        if (state.pending != null) return "等待 H7 回执"
        if (sample && !sample.selectable) return "当前 H7 / Pi 遥测版本不支持独立下发"
        if (state.passive) return "只读观测中，断开后连接试验通道可下发"
        if (!state.connected) return "连接试验通道后可下发"
        if (!sample) return "等待新鲜 H7 遥测"
        if (!sample.enabled) return "SW2 已失能"
        return selection === sample.sources ? "与 H7 当前组合一致" : ""
    }
    function sourceName(mask) {
        var names = []
        for (var i = 0; i < 4; i++) if (mask & (1 << i)) names.push(sources[i])
        return names.length ? names.join(" + ") : "全部关闭"
    }
    function applySelection(supported) {
        bridge.action("set_sources", {mask: selection, supported: supported})
    }
    readonly property var torqueFields: ["closed_loop_nm", "gravity_nm", "friction_nm", "inertia_nm", "output_nm", "measured_nm"]
    readonly property var angleFields: ["target_rad", "actual_rad"]
    readonly property var torqueLabels: ["闭环", "重力", "摩擦", "惯量", "总输出", "实测"]
    readonly property var angleLabels: ["目标角", "实测角"]
    readonly property var torqueColors: ["#79aafd", "#69d7c7", "#fbad73", "#e39cdb", "#eee9ab", "#f2f5fa"]
    readonly property var angleColors: ["#b399fa", "#7ebcff"]
    property var history: []
    property int revision: 0
    property int seconds: 15

    function display(value) {
        return typeof value === "number" && isFinite(value) ? value.toFixed(3) : "—"
    }

    onSampleChanged: {
        if (!sample) return
        var last = history.length ? history[history.length - 1] : null
        if (last && last.session !== sample.session) {
            history = []
            last = null
        }
        if (last && sample.time <= last.time) return
        history.push(sample)
        while (history.length > 1 && sample.time - history[0].time > 30.25) history.shift()
        revision++
    }

    component Readout: Label {
        color: "#a9bdca"
        font.pixelSize: 14
    }

    component Plot: Rectangle {
        id: plot
        property string title
        property string unit
        property var fields
        property var labels
        property var colors
        property int selectedAxis: axis.currentIndex
        property int updates: root.revision
        property int windowSeconds: root.seconds
        color: "#18222d"
        border.color: "#344553"
        radius: 5
        property int visibleFields: (1 << fields.length) - 1
        onVisibleFieldsChanged: canvas.requestPaint()
        onSelectedAxisChanged: canvas.requestPaint()
        onUpdatesChanged: canvas.requestPaint()
        onWindowSecondsChanged: canvas.requestPaint()

        ColumnLayout {
            anchors.fill: parent
            anchors.margins: 13
            spacing: 4
            RowLayout {
                Layout.fillWidth: true
                Label { text: plot.title + "  " + plot.unit; color: "#eaf4fa"; font.pixelSize: 17; font.bold: true }
                Item { Layout.fillWidth: true }
                Repeater {
                    model: plot.labels
                    delegate: ToolButton {
                        required property int index
                        required property string modelData
                        text: modelData + "  " + root.display(root.sample ?
                            root.sample[plot.fields[index]][plot.selectedAxis] : null)
                        palette.buttonText: plot.visibleFields & (1 << index) ? plot.colors[index] : "#74818a"
                        onClicked: plot.visibleFields ^= (1 << index)
                        ToolTip.visible: hovered
                        ToolTip.text: "显示或隐藏" + modelData + "曲线"
                    }
                }
            }
            Canvas {
                id: canvas
                Layout.fillWidth: true
                Layout.fillHeight: true
                onWidthChanged: requestPaint()
                onHeightChanged: requestPaint()
                onPaint: {
                    var ctx = getContext("2d")
                    ctx.reset()
                    ctx.clearRect(0, 0, width, height)
                    var left = 60, right = Math.max(left + 1, width - 14)
                    var top = 12, bottom = Math.max(top + 1, height - 28)
                    var records = root.history
                    var end = records.length ? records[records.length - 1].time : 0
                    var begin = end - plot.windowSeconds
                    var visible = records.filter(p => p.time >= begin)
                    var low = Infinity, high = -Infinity
                    for (var i = 0; i < visible.length; ++i) {
                        for (var j = 0; j < plot.fields.length; ++j) {
                            if (!(plot.visibleFields & (1 << j))) continue
                            var val = visible[i][plot.fields[j]][plot.selectedAxis]
                            if (typeof val === "number") { low = Math.min(low, val); high = Math.max(high, val) }
                        }
                    }
                    if (!isFinite(low)) { low = -1; high = 1 }
                    var padding = Math.max((high - low) * 0.10, 0.01)
                    low -= padding
                    high += padding
                    ctx.font = "12px sans-serif"
                    ctx.fillStyle = "#9eb2c1"
                    ctx.strokeStyle = "#344552"
                    ctx.lineWidth = 1
                    for (i = 0; i <= 4; ++i) {
                        var y = top + (bottom - top) * i / 4
                        var x = left + (right - left) * i / 4
                        ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(right, y); ctx.stroke()
                        ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke()
                        ctx.textAlign = "right"
                        ctx.fillText((high - (high - low) * i / 4).toFixed(2), left - 8, y + 4)
                        ctx.fillText((-plot.windowSeconds * (4 - i) / 4).toFixed(1) + " s",
                                     Math.max(x + 12, left + 12), bottom + 19)
                    }
                    if (!visible.length) {
                        ctx.textAlign = "center"
                        ctx.fillText("等待实时样本", (left + right) / 2, (top + bottom) / 2)
                        return
                    }
                    for (i = 1; i < visible.length; ++i) {
                        if (visible[i].sources === visible[i - 1].sources) continue
                        x = left + (visible[i].time - begin) * (right - left) / plot.windowSeconds
                        ctx.strokeStyle = "#8292a1"
                        ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke()
                    }
                    for (j = 0; j < plot.fields.length; ++j) {
                        if (!(plot.visibleFields & (1 << j))) continue
                        ctx.strokeStyle = plot.colors[j]
                        ctx.lineWidth = 1.8
                        ctx.beginPath()
                        var previous = false, previousTime = 0
                        for (i = 0; i < visible.length; ++i) {
                            var p = visible[i]
                            val = p[plot.fields[j]][plot.selectedAxis]
                            if (typeof val !== "number") { previous = false; continue }
                            x = left + (p.time - begin) * (right - left) / plot.windowSeconds
                            y = bottom - (val - low) * (bottom - top) / (high - low)
                            if (previous && p.time - previousTime <= 0.2) ctx.lineTo(x, y)
                            else ctx.moveTo(x, y)
                            previous = true
                            previousTime = p.time
                        }
                        ctx.stroke()
                    }
                }
            }
        }
    }

    Dialog {
        id: confirmNoPd
        title: "关闭位置与速度闭环"
        anchors.centerIn: parent
        modal: true
        standardButtons: Dialog.Ok | Dialog.Cancel
        Label {
            width: 360
            wrapMode: Text.WordWrap
            text: "所选输出不含闭环。确认机械臂已有支撑，且能立即操作 SW2 失能。"
        }
        onAccepted: root.applySelection(true)
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 19
        spacing: 9
        RowLayout {
            Layout.fillWidth: true
            Label { text: "H7 力矩观测"; color: "#f1f6fa"; font.pixelSize: 27; font.bold: true }
            Item { Layout.fillWidth: true }
            TextField { id: host; text: "10.42.0.1"; placeholderText: "泰山派 IP"; Layout.preferredWidth: 142 }
            SpinBox { id: port; from: 1; to: 65535; value: 18791; editable: true }
            Button {
                text: "只读观测"; enabled: !root.state.connected && !root.state.connecting
                onClicked: root.bridge.action("observe", {host:host.text})
            }
            Button {
                text: root.state.connected || root.state.connecting ? "断开" : "连接试验通道"
                onClicked: root.state.connected || root.state.connecting ? root.bridge.action("disconnect", {}) :
                           root.bridge.action("connect", {host: host.text, port: port.value})
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Repeater {
                model: root.sources
                CheckBox {
                    required property int index
                    required property string modelData
                    text: modelData
                    checked: !!(root.selection & (1 << index))
                    onClicked: root.selection ^= (1 << index)
                }
            }
            Button {
                text: "应用到 H7"
                enabled: root.applyReason.length === 0
                onClicked: (root.selection & 1) ? root.applySelection(false) : confirmNoPd.open()
            }
            Item { Layout.fillWidth: true }
            Readout { text: "关节" }
            ComboBox { id: axis; model: root.names; currentIndex: 3; Layout.preferredWidth: 135 }
            ComboBox {
                model: ["最近 5 秒", "最近 15 秒", "最近 30 秒"]
                Layout.preferredWidth: 154
                currentIndex: 1
                onActivated: root.seconds = [5, 15, 30][currentIndex]
            }
        }
        Readout {
            Layout.fillWidth: true
            elide: Text.ElideRight
            text: "待应用  " + root.sourceName(root.selection) + "    |    H7 当前  " +
                (root.sample ? root.sourceName(root.sample.sources) : "—") +
                (root.applyReason ? "    ·    " + root.applyReason : "") +
                (root.state.connected && root.state.message ? "    ·    " + root.state.message : "")
        }
        Plot {
            Layout.fillWidth: true
            Layout.fillHeight: true
            title: "关节力矩"; unit: "N·m"
            fields: root.torqueFields; labels: root.torqueLabels; colors: root.torqueColors
        }
        Plot {
            Layout.fillWidth: true
            Layout.fillHeight: true
            title: "关节角"; unit: "rad"
            fields: root.angleFields; labels: root.angleLabels; colors: root.angleColors
        }
        Readout {
            text: "摩擦和惯量为限幅前请求，实测为驱动反馈。达妙闭环及总输出为估算值。点击图例可显隐曲线。"
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
        }
    }
}
