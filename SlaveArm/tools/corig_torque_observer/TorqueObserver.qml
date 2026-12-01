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
    readonly property var modes: ["闭环 + 重补", "仅闭环", "仅重补"]
    readonly property var torqueFields: ["gravity_nm", "closed_loop_nm", "output_nm"]
    readonly property var angleFields: ["target_rad", "actual_rad"]
    readonly property var torqueLabels: ["重补力矩", "闭环力矩", "总输出力矩"]
    readonly property var angleLabels: ["目标角", "实测角"]
    readonly property var torqueColors: ["#69d7c7", "#fbad73", "#eee9ab"]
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
                    delegate: RowLayout {
                        required property int index
                        required property string modelData
                        Rectangle { width: 13; height: 3; color: plot.colors[index] }
                        Readout {
                            text: modelData + "  " + root.display(root.sample ?
                                root.sample[plot.fields[index]][plot.selectedAxis] : null)
                        }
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
                        if (visible[i].mode === visible[i - 1].mode) continue
                        x = left + (visible[i].time - begin) * (right - left) / plot.windowSeconds
                        ctx.strokeStyle = "#8292a1"
                        ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke()
                    }
                    for (j = 0; j < plot.fields.length; ++j) {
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
        id: confirmGravity
        title: "切换到仅重补"
        anchors.centerIn: parent
        modal: true
        standardButtons: Dialog.Ok | Dialog.Cancel
        Label {
            width: 360
            wrapMode: Text.WordWrap
            text: "仅重补关闭位置和速度闭环。确认机械臂已有支撑，且能立即操作 SW2 失能。"
        }
        onAccepted: root.bridge.action("set_mode", {mode: 2, supported: true})
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 19
        spacing: 9
        RowLayout {
            Layout.fillWidth: true
            Label { text: "H7 重补观测"; color: "#f1f6fa"; font.pixelSize: 27; font.bold: true }
            Item { Layout.fillWidth: true }
            TextField { id: host; text: "10.42.0.1"; placeholderText: "泰山派 IP"; Layout.preferredWidth: 142 }
            SpinBox { id: port; from: 1; to: 65535; value: 18791; editable: true }
            Button {
                text: root.state.connected || root.state.connecting ? "断开" : "连接试验通道"
                onClicked: root.state.connected || root.state.connecting ? root.bridge.action("disconnect", {}) :
                           root.bridge.action("connect", {host: host.text, port: port.value})
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Repeater {
                model: root.modes
                Button {
                    required property int index
                    required property string modelData
                    text: modelData
                    readonly property bool activeMode: !!root.sample && root.sample.mode === index
                    palette.button: activeMode ? "#31535e" : "#213140"
                    palette.buttonText: "#edf5fa"
                    enabled: !!root.sample && root.sample.enabled && root.state.usb_live &&
                             (root.state.pending === null || root.state.pending === undefined)
                    onClicked: index === 2 ? confirmGravity.open() :
                               root.bridge.action("set_mode", {mode: index, supported: false})
                }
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
            text: (root.sample ? "实际模式  " + root.modes[root.sample.mode] +
                (root.sample.enabled ? "   ·   SW2 已使能   ·   " : "   ·   已失能   ·   ") : "") +
                (root.state.message || "运行工程后连接泰山派。连接试验通道会请求停止此前动作。")
        }
        Plot {
            Layout.fillWidth: true
            Layout.fillHeight: true
            title: "命令力矩"; unit: "N·m"
            fields: root.torqueFields; labels: root.torqueLabels; colors: root.torqueColors
        }
        Plot {
            Layout.fillWidth: true
            Layout.fillHeight: true
            title: "关节角"; unit: "rad"
            fields: root.angleFields; labels: root.angleLabels; colors: root.angleColors
        }
        Readout {
            text: "Yaw 至 Pitch3 的闭环及总力矩由达妙下发参数与反馈估算。夹爪曲线使用驱动轴角度。竖线表示模式切换。"
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
        }
    }
}
