import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: root
    required property var bridge
    implicitWidth: 1120
    implicitHeight: 780
    color: "#101820"
    readonly property var s: bridge.state && bridge.state.state ? (bridge.state.state.script_state || {}) : ({})
    readonly property var motion: s.motion || ({})
    property int pose: 0
    property int mass: 0
    property int axis: 3
    property bool details: false
    property var deletion: null
    onPoseChanged: deletion = null
    onMassChanged: deletion = null
    onTrialsChanged: {
        if (deletion && !(trials || []).some(function(r){return r.id===deletion.id && r.token===deletion.token}))
            deletion = null
    }
    property var axes: ["Yaw","Pitch1","Roll1","Pitch2","Roll2","Pitch3","Roll3"]
    property var trials: s.trials || []
    property var selectedTrials: trials.filter(function(r){return r.pose===pose && r.label===mass}).reverse()
    readonly property color ink: "#edf4f5"
    readonly property color muted: "#a8bac3"
    readonly property color mint: "#72e3c4"
    readonly property color amber: "#f6c37a"
    function numeric(x) { return typeof x==="number" && isFinite(x) }
    function fmt(x,n) {return numeric(x) ? x.toFixed(n) : "—"}
    function count(p,m) {return trials.filter(function(r){return r.pose===p && r.label===m}).length}
    function field(a,i){return a && a.length>i ? a[i] : null}
    function worst() {
        var d=s.delta||[]; if(!d.length)return ""
        var i=0; for(var j=1;j<d.length;j++)if(Math.abs(d[j])>Math.abs(d[i]))i=j
        return axes[i]+"  "+fmt(d[i],4)+" rad"
    }
    component Caption: Label {color:root.muted; font.pixelSize:14}
    component Heading: Label {color:root.ink; font.pixelSize:19; font.bold:true}
    component Card: Rectangle {color:"#19252e"; border.color:"#30434e"; radius:8}
    component Trend: Canvas {
        id: chart
        property bool torque: false
        property var rows: root.s.trace||[]
        property int axisIndex:root.axis
        onRowsChanged:requestPaint()
        onAxisIndexChanged:requestPaint()
        onWidthChanged:requestPaint()
        onHeightChanged:requestPaint()
        onPaint:{
            var c=getContext("2d");c.clearRect(0,0,width,height)
            var l=48,r=width-8,t=10,b=height-22
            if(r<=l||b<=t)return
            var end=root.s.now||0, min=torque ? -0.5:0,max=torque ? 0.5:800
            function value(row){return torque ? root.field(row[2],axisIndex):row[1]}
            for(var row of rows){var v=value(row);if(root.numeric(v)){min=Math.min(min,v);max=Math.max(max,v)}}
            c.font="12px sans-serif";c.lineWidth=1;c.textAlign="right"
            for(var i=0;i<3;i++){
                var y=t+(b-t)*i/2;c.strokeStyle="#34454f";c.beginPath();c.moveTo(l,y);c.lineTo(r,y);c.stroke()
                c.fillStyle="#a8bac3";c.fillText((max-(max-min)*i/2).toFixed(torque?1:0),l-7,y+4)
            }
            c.textAlign="left";c.fillText("−15 s",l,height-3);c.textAlign="right";c.fillText("现在",r,height-3)
            c.beginPath();c.lineWidth=2;c.strokeStyle=torque?"#a3bafa":"#72e3c4"
            var pen=false,prev=0
            for(var a of rows){
                var z=value(a),x=l+(a[0]-end+15)*(r-l)/15
                if(!root.numeric(z)||x<l){pen=false;continue}
                var yy=b-(z-min)*(b-t)/(max-min)
                if(!pen||a[0]-prev>=.5)c.moveTo(x,yy);else c.lineTo(x,yy)
                pen=true;prev=a[0]
            }
            c.stroke()
        }
    }
    ScrollView {
        id:scroll; anchors.fill:parent; clip:true; contentWidth:availableWidth
        ScrollBar.horizontal.policy:ScrollBar.AlwaysOff
        ColumnLayout {
            width:scroll.availableWidth; spacing:12
            RowLayout {
                Layout.fillWidth:true; Layout.leftMargin:24;Layout.rightMargin:24;Layout.topMargin:16
                Label{text:"夹持称重";font.pixelSize:28;font.bold:true;color:root.ink}
                Item{Layout.fillWidth:true}
                Caption{text:"泰山派 IP"}
                TextField{id:host;objectName:"weigh.host";text:"10.42.0.1";enabled:!root.s.connected;Layout.preferredWidth:145}
                Button{objectName:"weigh.connect";text:root.s.connected?"断开观测":"连接观测"
                    onClicked:root.s.connected?root.bridge.action("disconnect",{}):root.bridge.action("connect",{host:host.text,port:8080})}
            }
            RowLayout {
                Layout.fillWidth:true;Layout.leftMargin:24;Layout.rightMargin:24;spacing:12
                Card {
                    Layout.preferredWidth:345;Layout.preferredHeight:200
                    ColumnLayout {
                        anchors.fill:parent;anchors.margins:18;spacing:3
                        Caption{text:"当前夹持重量"}
                        RowLayout { spacing:9
                            Label{text:root.fmt(root.s.grams,0);color:root.mint;font.pixelSize:55;font.bold:true}
                            Caption{text:"g";font.pixelSize:23}
                        }
                        Label{text:root.s.status||"未连接";color:root.s.status==="稳定"?root.mint:root.amber;font.pixelSize:16}
                        Caption{text:"样本年龄   "+root.fmt(root.s.age_ms,0)+" ms"}
                    }
                }
                Card {
                    Layout.fillWidth:true;Layout.preferredHeight:200
                    ColumnLayout {anchors.fill:parent;anchors.margins:14
                        Heading{text:"重量趋势  ·  g"}
                        Trend {Layout.fillWidth:true;Layout.fillHeight:true}
                    }
                }
            }
            Card {
                Layout.fillWidth:true;Layout.leftMargin:24;Layout.rightMargin:24;Layout.preferredHeight:88
                ColumnLayout { anchors.fill:parent;anchors.margins:10;spacing:2
                    RowLayout {
                        Heading{text:"ROS 实机规划"}
                        Caption{text:"速度 / 加速度  20%"}
                        Item{Layout.fillWidth:true}
                        Button{objectName:"weigh.launchRos";text:root.motion.owned?"ROS 已启动":"启动 ROS 实机规划";enabled:!root.motion.owned
                            onClicked:root.bridge.action("launch_ros",{host:host.text})}
                        Button{objectName:"weigh.hold";text:"请求确认保持";visible:root.motion.can_prepare===true;enabled:!root.s.pending
                            onClicked:root.bridge.action("request_hold",{})}
                        Button{objectName:"weigh.move";opacity:enabled?1:0.5;text:"规划并移至姿态 "+(root.pose+1);enabled:root.motion.ready===true&&!root.s.pending
                            onClicked:root.bridge.action("move_preset",{pose:root.pose})}
                        Button{objectName:"weigh.stop";text:"停止运动";enabled:root.motion.linked===true
                            onClicked:root.bridge.action("stop_motion",{})}
                    }
                    Caption {Layout.fillWidth:true;elide:Text.ElideRight;text:root.motion.message||"ROS 实机规划未启动"}
                }
            }
            Label { Layout.leftMargin:26;color:root.s.warn?root.amber:root.muted;font.pixelSize:15
                text:root.numeric(root.s.nearest) ? ("最近姿态 "+(root.s.nearest+1)+"     最大偏差  "+root.worst()+(root.s.warn?"     超出标定姿态":"")+(root.numeric(root.s.reference)&&root.s.reference!==root.s.nearest?"     采用姿态 "+(root.s.reference+1)+" 的标定":"")):"等待七轴实测姿态"}
            RowLayout {
                Layout.fillWidth:true;Layout.leftMargin:24;Layout.rightMargin:24;spacing:12
                Card {
                    Layout.fillWidth:true;Layout.preferredHeight:262
                    ColumnLayout { anchors.fill:parent;anchors.margins:14;spacing:5
                        Heading{text:"采样记录"}
                        GridLayout {
                            columns:4;columnSpacing:6;rowSpacing:3;Layout.fillWidth:true
                            Repeater {model:16
                                delegate: Rectangle {
                                    required property int index
                                    property int row:Math.floor(index/4)-1
                                    property int col:index%4-1
                                    property int labelMass:col>=0?[0,400,800][col]:0
                                    property bool cell:row>=0 && col>=0
                                    property bool chosen:cell && root.pose===row && root.mass===labelMass
                                    Layout.fillWidth:true;Layout.preferredWidth:115;Layout.preferredHeight:32;radius:4
                                    color:cell?(chosen?"#21594f":"#233440"):"transparent"
                                    border.color:chosen?root.mint:"transparent"
                                    Label {anchors.centerIn:parent;color:parent.chosen?root.mint:root.ink;font.pixelSize:14
                                        text:parent.cell?root.count(parent.row,parent.labelMass)+" 次":
                                            (parent.index===0?"":parent.row<0?["空夹 · 标定","400 g · 标定","800 g · 验证"][parent.col]:"姿态 "+(parent.row+1))}
                                    MouseArea{anchors.fill:parent;enabled:parent.cell && !root.s.pending;onClicked:{root.pose=parent.row;root.mass=parent.labelMass}}
                                }
                            }
                        }
                        RowLayout {
                            Button {objectName:"weigh.record";text:"记录一次：姿态 "+(root.pose+1)+" · "+(root.mass?root.mass+" g":"空夹")
                                enabled:root.s.connected===true && root.s.can_record===true && !root.s.pending && !root.motion.pending
                                onClicked:root.bridge.action("record",{pose:root.pose,label:root.mass})}
                            Button {text:"取消记录";visible:!!root.s.pending;onClicked:root.bridge.action("cancel",{})}
                            Item{Layout.fillWidth:true}
                            Button{objectName:"weigh.fit";text:"计算标定";enabled:!root.s.pending && [0,1,2].some(function(p){return root.count(p,0)>0&&root.count(p,400)>0})
                                onClicked:root.bridge.action("fit",{})}
                        }
                    }
                }
                Card {Layout.preferredWidth:332;Layout.preferredHeight:262
                    ColumnLayout {anchors.fill:parent;anchors.margins:14
                        Heading{text:"姿态 "+(root.pose+1)+"   /   "+(root.mass?root.mass+" g":"空夹")}
                        Caption{text:"独立取放   "+root.selectedTrials.length+" 次"}
                        ListView {Layout.fillWidth:true;Layout.fillHeight:true;clip:true;model:root.selectedTrials;spacing:5
                            delegate:RowLayout {
                                id: trialRow
                                required property var modelData
                                width:ListView.view.width
                                Label {Layout.fillWidth:true;color:root.ink;font.pixelSize:13;wrapMode:Text.Wrap
                                    text:trialRow.modelData.at.slice(5,19).replace("T","  ")+"    "+root.fmt(trialRow.modelData.grams,0)+" g"+
                                        (trialRow.modelData.label===800&&root.numeric(trialRow.modelData.grams)?"    偏差 "+root.fmt(trialRow.modelData.grams-800,0)+" g":"")+
                                        (trialRow.modelData.error_rad>.01?"    姿态偏差 "+root.fmt(trialRow.modelData.error_rad,3)+" rad":"")}
                                Button {text:"删除";objectName:"weigh.delete."+trialRow.modelData.id
                                    enabled:!root.s.pending && !root.deletion
                                    onClicked:root.deletion=trialRow.modelData}
                            }
                        }
                        ColumnLayout {
                            visible:!!root.deletion;Layout.fillWidth:true;spacing:2
                            Caption {Layout.fillWidth:true;wrapMode:Text.Wrap;color:root.amber
                                text:root.deletion?("删除姿态 "+(root.deletion.pose+1)+" · "+(root.deletion.label?root.deletion.label+" g":"空夹")+" · "+root.deletion.at.slice(0,19).replace("T"," ")+"？"+
                                    (root.deletion.label!==800&&(root.s.calibrated||[]).indexOf(String(root.deletion.pose))>=0?" 此姿态需重新标定。":"")):""}
                            RowLayout {
                                Button {text:"取消";objectName:"weigh.cancelDelete";onClicked:root.deletion=null}
                                Button {text:"确认删除";objectName:"weigh.confirmDelete";enabled:!!root.deletion && !root.s.pending
                                    onClicked:{
                                        var row=root.deletion
                                        root.deletion=null
                                        if(row) root.bridge.action("delete_trial",{id:row.id,token:row.token})
                                    }}
                            }
                        }
                        Caption {Layout.fillWidth:true;color:root.amber;wrapMode:Text.Wrap
                            text:root.numeric(root.s.nearest)&&root.s.nearest!==root.pose?"所选姿态 "+(root.pose+1)+"，实测最近为姿态 "+(root.s.nearest+1):""}
                    }
                }
            }
            Label {Layout.leftMargin:26;Layout.rightMargin:24;Layout.fillWidth:true;color:root.muted;wrapMode:Text.Wrap
                text:root.s.message || (root.s.calibrated&&root.s.calibrated.length?"已标定姿态 "+root.s.calibrated.map(function(p){return Number(p)+1}).join("、"):"空夹和 400 g 用于标定，800 g 单独验证。")}
            Button {Layout.leftMargin:24;objectName:"weigh.details";text:root.details?"收起七轴明细":"展开七轴明细";onClicked:root.details=!root.details}
            Card {visible:root.details;Layout.fillWidth:true;Layout.leftMargin:24;Layout.rightMargin:24;Layout.preferredHeight:320
                RowLayout {anchors.fill:parent;anchors.margins:14
                    ColumnLayout {Layout.fillWidth:true
                        RowLayout {Layout.fillWidth:true
                            Repeater{model:["关节","实测 / rad","偏差 / rad","力矩 / N·m","去皮 / N·m"]
                                delegate:Caption{required property var modelData;Layout.fillWidth:true;Layout.preferredWidth:75;text:modelData}}
                        }
                        Repeater {model:7
                            delegate:RowLayout {required property int index;id:line;Layout.fillWidth:true
                                Repeater {model:[root.axes[line.index],root.fmt(root.field(root.s.q,line.index),4),root.fmt(root.field(root.s.delta,line.index),4),
                                    root.fmt(root.field(root.s.tau,line.index),3),root.numeric(root.field(root.s.empty,line.index))&&root.numeric(root.field(root.s.tau,line.index))?
                                    root.fmt(root.s.tau[line.index]-root.s.empty[line.index],3):"—"]
                                    delegate:Label{required property var modelData;Layout.fillWidth:true;Layout.preferredWidth:75;text:modelData;color:root.ink}}
                            }
                        }
                    }
                    ColumnLayout {Layout.preferredWidth:345;Layout.fillHeight:true
                        ComboBox {objectName:"weigh.axis";model:root.axes;currentIndex:root.axis;onActivated:root.axis=currentIndex}
                        Trend {Layout.fillWidth:true;Layout.fillHeight:true;torque:true}
                    }
                }
            }
            Item{Layout.preferredHeight:12}
        }
    }
}
