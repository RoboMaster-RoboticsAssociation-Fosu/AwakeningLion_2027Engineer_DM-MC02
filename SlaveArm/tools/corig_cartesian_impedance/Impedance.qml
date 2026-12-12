import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    color: "#111a21"
    readonly property var s: bridge.state && bridge.state.state ? (bridge.state.state.script_state || {}) : ({})
    property double wallMs: Date.now()
    readonly property bool ticking: s.ui_time_ms > 0 && Math.abs(wallMs-s.ui_time_ms)<600
    readonly property bool live: ticking && !!s.fresh
    readonly property bool rosRunning: ticking && !!s.running
    readonly property var mode: live ? (s.mode || {}) : ({})
    readonly property var axes: ["Yaw", "Pitch1", "Roll1", "Pitch2", "Roll2", "Pitch3", "Roll3", "夹爪驱动"]
    readonly property var reasons: ["", "许可或会话中断", "控制周期中断", "驱动或反馈异常", "接管时运动中或承重超限", "参考租约过期", "参考无效或实测超速"]
    property int selected: 1
    property var history: []
    property double lastStamp: -1
    property double lastSession: -1
    function fmt(v) { return typeof v === "number" && isFinite(v) ? v.toFixed(2) : "—" }
    function valid(i) { return live && mode.phase===2 && (mode.valid & (1<<i)) && s.drive && typeof s.drive[i]==="number" && s.joint_cap && s.joint_cap[i]>0 }
    function tile(i) {
        if (!valid(i)) return "#36424a"
        const x=Math.min(1, Math.abs(s.drive[i])/s.joint_cap[i])
        return Qt.rgba(.12+.75*x,.55-.34*x,.37-.18*x,1)
    }
    Timer {
        interval: 100; running: true; repeat: true
        onTriggered: {
            root.wallMs=Date.now()
            if (!root.live || !root.mode.valid || root.s.stamp===root.lastStamp) return
            if (root.s.session!==root.lastSession || root.s.stamp<root.lastStamp) root.history=[]
            root.lastSession=root.s.session
            root.lastStamp=root.s.stamp
            root.history.push([root.s.stamp,root.s.command,root.s.measured,root.s.host_load ? root.s.host_load.applied_nm : [],root.mode.valid,root.s.joint_cap])
            while (root.history.length && root.lastStamp-root.history[0][0]>10000) root.history.shift()
            plot.requestPaint()
        }
    }
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 24; spacing: 14
        RowLayout {
            Layout.fillWidth: true
            Label {text:"上位机控制"; color:"white"; font.pixelSize:26; font.bold:true; Layout.fillWidth:true}
            Label {text:"泰山派 IP"; color:"#b8c7ce"}
            TextField {id:host; text:"10.42.0.1"; enabled: !root.rosRunning; Layout.preferredWidth:140}
            CheckBox {id:cargo; text:"已夹持 400 g"; enabled: !root.rosRunning}
            Button {text:root.rosRunning?"关闭 ROS":"打开 ROS"; enabled:root.ticking; onClicked: root.rosRunning ?
                root.bridge.action("stop_ros",{}) : root.bridge.action("open_ros",{host:host.text,loaded:cargo.checked})}
        }
        Label { Layout.fillWidth:true; wrapMode:Text.Wrap; color:"#a8cbd9"; text:(!root.ticking ? "无实时反馈" :
            (root.rosRunning && root.s.loopback ? "回环测试 · "+root.s.host+" · " : "")+(root.s.message || "等待打开 ROS"))+
            (root.live && root.mode.reason ? " · "+(root.reasons[root.mode.reason] || "H7 保持") : "")+
            (root.live && root.mode.lead_limited ? " · 末端参考超前量受限" : "") }
        Label {text:"各驱动折算到关节侧 · 下发 / 峰值限幅   N·m";color:"white";font.pixelSize:18}
        GridLayout {
            Layout.fillWidth:true; columns:4; columnSpacing:10; rowSpacing:10
            Repeater { model:8
                Rectangle {
                    required property int index
                    Layout.fillWidth:true; Layout.preferredHeight:95
                    color:root.tile(index); radius:5
                    border.width:root.selected===index?2:0; border.color:"#eef7ff"
                    Column {
                        anchors.centerIn: parent; spacing:4
                        Label {color:"white";text:root.axes[index]+(root.live && root.mode.braking & (1<<index) ? " · 制动" : ""); font.pixelSize:17}
                        Label {color:"white";font.pixelSize:22;font.bold:true;text:
                            (root.valid(index)?root.fmt(root.s.drive[index]):"—")+" / "+
                            (root.live && root.s.joint_cap?root.fmt(root.s.joint_cap[index]):"—")}
                        Label {color:"#eef7ff";font.pixelSize:12;anchors.horizontalCenter:parent.horizontalCenter
                            text:root.live && root.s.motor_peak ? "模组峰值 "+root.fmt(root.s.motor_peak[index])+" N·m" : ""}
                    }
                    MouseArea {anchors.fill:parent;onClicked:{root.selected=index;plot.requestPaint()}}
                }
            }
        }
        RowLayout {
            Layout.fillWidth:true
            Label {text:root.axes[root.selected]+(root.selected===6 ? " 腕部合力矩" : " 关节力矩")+" · N·m · "+(root.live ? "最近 10 秒" : "历史曲线");color:"white";font.pixelSize:18;Layout.fillWidth:true}
            Label {text:"H7 下发 "+root.fmt(root.live && root.s.command ? root.s.command[root.selected] : null);color:"#56e4b7"} Label {text:"反馈 "+root.fmt(root.live && root.s.measured ? root.s.measured[root.selected] : null);color:"#f0a25d"}
            Label {text:root.selected===7?"":"H7 补偿 "+root.fmt(root.live && root.s.host_load ? root.s.host_load.applied_nm[root.selected] : null);color:"#84a7ff"}
        }
        Label {
            Layout.fillWidth:true; color:"#b8c7ce"; wrapMode:Text.Wrap
            visible: !!root.s.vr_error || (root.live && root.selected<7 && !!root.s.host_load)
            text: {
                if (root.s.vr_error) return "VR 转发未连接 · "+root.s.vr_error
                const i=root.selected, load=root.s.host_load
                if (!load || i>=7) return ""
                const mask=i===6 ? 192 : (1<<i)
                const valid=(load.valid & mask)===mask
                return "Pi 请求 "+root.fmt(root.s.load_request ? root.s.load_request[i] : null)+
                    " → H7 应用 "+root.fmt(valid ? load.applied_nm[i] : null)+" N·m"+
                    ((load.limited & mask) ? " · H7 限幅" : "")
            }
        }
        Canvas {
            id:plot;Layout.fillWidth:true;Layout.fillHeight:true;Layout.minimumHeight:100
            onPaint: {
                const c=getContext("2d"), h=height, w=width, i=root.selected
                c.clearRect(0,0,w,h); c.fillStyle="#19262f";c.fillRect(0,0,w,h)
                let caps=(root.live && root.s.joint_cap && root.s.joint_cap.length===8) ? root.s.joint_cap : (root.history.length ? root.history[root.history.length-1][5] : [])
                let cap=caps[i] || 1
                if(i===6 && caps[7]) cap+=caps[7]
                c.fillStyle="#c6d0d5";c.font="12px sans-serif"
                c.fillText("+"+cap.toFixed(1),4,16);c.fillText("0",4,h/2-3);c.fillText("−"+cap.toFixed(1),4,h-6)
                c.strokeStyle="#496471";c.beginPath();c.moveTo(0,h/2);c.lineTo(w,h/2);c.stroke()
                const colors=["#56e4b7","#f0a25d","#84a7ff"]
                for(let k=1;k<=3;k++){
                    c.strokeStyle=colors[k-1];c.lineWidth=2;c.beginPath();let last=-1
                    for(const sample of root.history){
                        let v=sample[k] ? sample[k][i] : null
                        if(typeof v!=="number" || (k===1 && (!(sample[4] & (1<<i)) || (i===6 && !(sample[4] & 128))))){last=-1;continue}
                        const x=w*(1-(root.lastStamp-sample[0])/10000),y=h*(.5-.46*v/cap)
                        if(last<0 || sample[0]-last>350)c.moveTo(x,y);else c.lineTo(x,y)
                        last=sample[0]
                    }
                    c.stroke()
                }
            }
        }
    }
}
