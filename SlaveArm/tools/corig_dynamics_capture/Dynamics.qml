import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    readonly property var s: bridge.state && bridge.state.state ? (bridge.state.state.script_state || {}) : ({})
    readonly property color ink: "#e6eff2"
    readonly property color muted: "#a7bdc5"
    color: "#101a21"
    implicitWidth: 1120
    implicitHeight: 784
    component Words: Label { color: root.ink; font.pixelSize: 15; verticalAlignment: Text.AlignVCenter }
    component Small: Label { color: root.muted; font.pixelSize: 14; verticalAlignment: Text.AlignVCenter }
    component Card: Rectangle { color:"#192932"; border.color:"#344954"; radius:8 }
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 20; spacing: 10
        RowLayout {
            Layout.fillWidth: true
            Words { text:"七轴动态采集"; font.pixelSize:30; font.bold:true; Layout.fillWidth:true }
            Small {text:"泰山派 IP"}
            TextField {id: host; text:"10.42.0.1"; enabled:!root.s.connected; Layout.preferredWidth:132}
            Button {text:"检查反馈"; onClicked:root.bridge.action("probe",{host:host.text})}
            Button {text:"离线检查矩阵"; onClicked:root.bridge.action("preview",{})}
        }
        Small {text:root.s.health || "反馈检查仅读取 Pi 遥测"; Layout.fillWidth:true}
        Small {text:root.s.preview || "离线检查包含台架地面和整臂自碰撞"; Layout.fillWidth:true; elide:Text.ElideRight}
        Card {
            Layout.fillWidth:true; Layout.preferredHeight:108
            ColumnLayout {
                anchors.fill:parent; anchors.margins:12
                RowLayout {
                    Layout.fillWidth:true
                    Words { text: "实机控制"; font.bold:true; Layout.fillWidth:true }
                    Button {text:root.s.connected?"释放实机 ROS":"连接实机 ROS"; enabled:!root.s.active
                        onClicked:root.s.connected?root.bridge.action("release",{}):root.bridge.action("connect",{host:host.text})}
                    Button {text:"请求保持"; enabled:!!root.s.connected&&!root.s.active
                        onClicked:root.bridge.action("hold",{})}
                    Button {text:"空夹开始 / 续采"; enabled:!!root.s.ready&&!root.s.active&&root.s.count<13
                        onClicked:root.bridge.action("begin",{})}
                    Button {text:"暂停并保持"; enabled:!!root.s.active; onClicked:root.bridge.action("pause",{})}
                }
                Small {text:root.s.active?root.s.note:(root.s.gate || "实机已就绪，确认夹爪空载后开始"); wrapMode:Text.Wrap; Layout.fillWidth:true}
            }
        }
        RowLayout {
            Words {text:"动作矩阵"; font.bold:true; font.pixelSize:20; Layout.fillWidth:true}
            Words {text:(root.s.count||0)+" / 13 段完成"; color:"#75dbc8"}
            Button {text:"打开采集目录"; onClicked:root.bridge.action("folder",{})}
        }
        Card {
            Layout.fillWidth:true; Layout.fillHeight:true
            ColumnLayout {
                anchors.fill:parent; anchors.margins:12; spacing:2
                RowLayout {
                    Layout.fillWidth:true
                    Repeater {model:["动作段","用途","速度","加速度","程数","状态"]
                        Small {required property string modelData; text:modelData; Layout.fillWidth:true; Layout.preferredWidth:100}}
                }
                ListView {
                    Layout.fillWidth:true; Layout.fillHeight:true; clip:true
                    model:root.s.rows || []; spacing:1
                    delegate:Rectangle {
                        required property int index; required property var modelData
                        readonly property var cols:modelData.split("|")
                        width:ListView.view.width; height:Math.max(24, Math.min(32,(ListView.view.height-13)/13))
                        color:root.s.active&&root.s.current===index?"#234b50":index%2?"#1c303a":"#192932"
                        RowLayout {
                            anchors.fill:parent
                            Repeater {model:[(index+1)+"   "+cols[0],cols[1],cols[2],cols[3],cols[4],
                                (root.s.finished||[])[index]?"已保存":root.s.active&&root.s.current===index?"采集中":"待采"]
                                Words {required property var modelData; text:modelData; Layout.fillWidth:true; Layout.preferredWidth:100}}
                        }
                    }
                }
            }
        }
        Small {text:(root.s.note || "等待运行")+(root.s.active?" · 本次 "+root.s.frames+" 帧":""); Layout.fillWidth:true; wrapMode:Text.Wrap}
    }
}

