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
    readonly property var report: status.fit_report || ({})
    readonly property var experiment: status.sampling || ({})
    readonly property var motion: (status.transport && status.transport.ros_motion) || ({})
    readonly property bool busy: ["positioning", "planning", "running", "homing", "fitting"].indexOf(experiment.phase) >= 0
    readonly property bool preparingAllowed: confirmWorkspace.checked && root.dataReady && !root.busy
    readonly property var names: ["Yaw", "Pitch1", "Roll1", "Pitch2", "Roll2", "Pitch3", "Roll3"]
    readonly property bool dataReady: !!(status.transport && status.transport.usb_feedback_live)
                                      && !!feedback.sample_fresh
                                      && (feedback.motion_feedback_mask & 127) === 127
    function fmt(value, digits) {
        return typeof value === "number" && isFinite(value) ? value.toFixed(digits === undefined ? 3 : digits) : "—"
    }
    function channel(field, axis) {
        return report[field] && report[field].length > axis ? report[field][axis] : undefined
    }
    function selectedPath(url) {
        var file = decodeURIComponent(url.toString())
        if (file.startsWith("file:///") && file.charAt(9) === ":") return file.slice(8)
        if (file.startsWith("file://")) return file.slice(7)
        return file
    }
    component Header: Label { color: "#edf5fc"; font.bold: true; font.pixelSize: 21 }
    component Caption: Label { color: "#bacbdd"; font.pixelSize: 15 }
    component NumberCell: Label { color: "#edf5fc"; font.pixelSize: 15; font.family: "Consolas"; Layout.fillWidth: true }
    component Rule: Rectangle { color: "#2c4050"; Layout.fillWidth: true; height: 1 }
    FileDialog {
        id: pick
        title: "选择双向停稳采样数据"
        nameFilters: ["辨识数据 (*.json)"]
        onAccepted: dataPath.text = root.selectedPath(selectedFile)
    }
    FileDialog {
        id: saveFit
        title: "导出重补参数"
        fileMode: FileDialog.SaveFile
        nameFilters: ["辨识参数 (*.json)"]
        defaultSuffix: "json"
        onAccepted: bridge.action("export_fit", {path: root.selectedPath(selectedFile)})
    }
    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 24
        spacing: 18
        Header { text: "Roll 轴重补辨识" }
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
        Rule {}
        CheckBox {
            id: confirmWorkspace
            objectName: "gravity.confirmWorkspace"
            text: "已核对零位、方向和工作区，允许移动到准备姿态"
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
                onClicked: bridge.action("prepare_sampling", {confirmed: confirmWorkspace.checked})
            }
            Button {
                text: experiment.phase === "suspended" ? "继续采样" : "开始自动采样"
                objectName: "gravity.startSampling"
                enabled: root.preparingAllowed && (experiment.phase === "ready" ||
                         (experiment.phase === "suspended" && status.transport.ros_ready))
                onClicked: bridge.action(experiment.phase === "suspended" ? "resume_sampling" : "start_sampling",
                                         {confirmed: confirmWorkspace.checked})
            }
            Button {
                text: "停止"
                objectName: "gravity.cancelSampling"
                enabled: root.busy || experiment.phase === "ready" || experiment.phase === "suspended"
                onClicked: bridge.action("cancel_sampling", {})
            }
        }
        Caption {
            objectName: "gravity.samplingStatus"
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            text: (root.busy && motion.phase === "waiting" ? motion.message :
                   (experiment.message || "准备动作到位后，自动采样仅移动 Roll1、Roll2、Roll3，优先补充 Roll1。"))
                + (experiment.warning ? "  提示：" + experiment.warning : "")
                + (experiment.poses && experiment.phase !== "positioning"
                   ? "  姿态 " + (experiment.done || 0) + " / " + experiment.poses : "")
        }
        Rule {}
        RowLayout {
            Layout.fillWidth: true
            TextField {
                id: dataPath
                objectName: "gravity.dataset"
                Layout.fillWidth: true
                selectByMouse: true
                placeholderText: "双向停稳采样 JSON"
            }
            Button { text: "选择数据"; objectName: "gravity.chooseDataset"; onClicked: pick.open() }
            Button {
                text: "开始辨识"
                objectName: "gravity.fit"
                enabled: !root.busy && dataPath.text.trim().length > 0
                onClicked: bridge.action("fit_gravity", {path: dataPath.text.trim()})
            }
        }
        Caption {
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            text: status.fit_error || (report.fit_poses ? (report.validation_poses ? "拟合完成，含独立姿态误差。" : "拟合完成，实机重补可稍后验证。") :
                                      "导入同一开度下的正反向停稳数据，计算重力参数和独立姿态误差。")
            color: status.fit_error ? "#ffb4ab" : "#bacbdd"
        }
        RowLayout {
            Layout.fillWidth: true
            NumberCell { text: "拟合姿态 " + (report.fit_poses || "—") }
            NumberCell { text: "验证姿态 " + report.validation_poses; visible: !!report.validation_poses }
            NumberCell { text: "样本 " + (report.samples || "—") }
            NumberCell { objectName: "gravity.observableRank"; text: "可辨识秩 " + (report.rank || "—") }
        }
        Rule {}
        RowLayout {
            Layout.fillWidth: true
            Caption { text: "关节"; Layout.preferredWidth: 110 }
            Caption { text: "拟合 RMS（N·m）"; Layout.fillWidth: true }
            Caption { text: "独立验证 RMS（N·m）"; Layout.fillWidth: true; visible: !!report.validation_poses }
        }
        Repeater {
            model: root.names
            RowLayout {
                required property string modelData
                required property int index
                Layout.fillWidth: true
                Caption { text: parent.modelData; Layout.preferredWidth: 110 }
                NumberCell { text: root.fmt(root.channel("fit_rmse_nm", index), 4) }
                NumberCell { objectName: "gravity.validation." + index; text: root.fmt(root.channel("validation_rmse_nm", index), 4); visible: !!report.validation_poses }
            }
        }
        Button {
            text: "导出参数"
            objectName: "gravity.exportFit"
            enabled: !!report.fit_poses
            onClicked: saveFit.open()
        }
        Item { Layout.fillHeight: true }
    }
}

