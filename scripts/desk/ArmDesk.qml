import QtQuick 2.12
import QtQuick.Layouts 1.12
import QtQuick.Controls 2.12

Rectangle {
    id: desk
    Layout.minimumWidth: 348
    Layout.minimumHeight: 520
    implicitWidth: 352
    implicitHeight: 690
    color: "#f7f9fc"
    property var info: ArmDesk.data
    property int mode: info.mode || 0
    property bool ready: info.ready || false
    property color ink: "#142d44"
    property color teal: "#006858"
    property color borderTone: "#d6dee7"
    property var names: ["Base", "Shoulder", "Elbow", "Forearm", "Wrist", "Tool"]
    property var pos: ["Q","W","E","R","T","Y"]
    property var neg: ["A","S","D","F","G","H"]
    property int gap: height > 630 ? 11 : 7
    property int marginSize: 16
    property int rowH: Math.max(42,Math.min(64,Math.floor((height-275-5*gap)/6)))
    Column {
        anchors { left: parent.left; right: parent.right; top: parent.top; margins: desk.marginSize; rightMargin: 25 }
        spacing: desk.gap
        Row {
            width: parent.width; height: 30; spacing: 8
            Text { text:"Arm control"; color:desk.ink; font.pixelSize:23; font.bold:true; width:parent.width-101 }
            Rectangle {
                width:92; height:25; radius:5
                color:desk.ready ? "#d5f3e7" : "#ffedcc"
                Text { anchors.centerIn:parent; font.pixelSize:11; font.bold:true; color:desk.ready?desk.teal:"#83500c"
                    text:desk.ready ? "●  LIVE" : "●  WAITING" }
            }
        }
        Row {
            width:parent.width; height:40; spacing:6
            Repeater {
                model: ["Keyboard   F5","STM32 joystick"]
                Rectangle {
                    width: (parent.width-6)/2; height:40; radius:6
                    property bool chosen: index===0 ? desk.mode===0 : desk.mode!==0
                    color:chosen ? desk.ink : sourceMouse.containsMouse ? "#e3edf3":"white"
                    border.color:chosen?desk.ink:desk.borderTone
                    Text { anchors.centerIn:parent; color:parent.chosen?"white":desk.ink; text:modelData; font.bold:true; font.pixelSize:14 }
                    MouseArea { id:sourceMouse; anchors.fill:parent; hoverEnabled:true; cursorShape:Qt.PointingHandCursor
                        onClicked: ArmDesk.selectMode(index===0 ? 0 : (desk.mode||1)) }
                }
            }
        }
        Row {
            width:parent.width; height:35; spacing:6
            Repeater {
                model:["F6   J1 / J2","F7   J3 / J4","F8   J5 / J6"]
                Rectangle {
                    width:(parent.width-12)/3; height:35; radius:5
                    color:desk.mode===index+1?desk.teal:pairMouse.containsMouse?"#deeeeb":"#e9eef4"
                    Text { anchors.centerIn:parent; font.pixelSize:13; font.bold:true; text:modelData
                        color:desk.mode===index+1?"white":desk.ink }
                    MouseArea { id:pairMouse; anchors.fill:parent; hoverEnabled:true; cursorShape:Qt.PointingHandCursor
                        onClicked:ArmDesk.selectMode(index+1) }
                }
            }
        }
        Rectangle {
            width:parent.width; height:52; radius:6
            color: desk.info.issue ? "#ffefd7":"#e2f2f1"
            Text { anchors {left:parent.left; right:parent.right; verticalCenter:parent.verticalCenter; margins:11}
                text:desk.info.note || "Waiting for Gazebo and joint feedback…"
                font.pixelSize:14; wrapMode:Text.WordWrap; color:desk.info.issue?"#815000":"#045f58" }
        }
        Column {
            width:parent.width
            Repeater {
                model:6
                Rectangle {
                    id:jointRow
                    width:parent.width; height:desk.rowH
                    property int j:index
                    property bool selected: desk.mode>0 && Math.floor(j/2)+1===desk.mode
                    property real deg:desk.info.degrees ? desk.info.degrees[j] : 0
                    property real span: [180,90,114.6,180,114.6,180][j]
                    color:selected?"#e1f4ef":"transparent"
                    Rectangle { width:parent.width; height:1; color:desk.borderTone }
                    Text { x:3; anchors.verticalCenter:parent.verticalCenter; color:selected?desk.teal:"#597187"; font.bold:true; font.pixelSize:13
                        text:selected ? (index%2===0?"X":"Y") : ("J"+(index+1)) }
                    Text { x:32; anchors.verticalCenter:parent.verticalCenter; font.pixelSize:15; color:desk.ink
                        text:desk.names[index]; font.bold:true }
                    Text { anchors {right:keys.left;rightMargin:10;verticalCenter:parent.verticalCenter}
                        color:desk.ink; font.pixelSize:15; text:desk.info.degrees ? (Math.abs(deg)<0.05?"0.0":deg.toFixed(1))+"°" : "—" }
                    Row {
                        id:keys; anchors {right:parent.right;verticalCenter:parent.verticalCenter} spacing:6
                        Repeater {
                            model:2
                            Rectangle {
                                property int k: (jointRow.j+1)*(index===0?-1:1)
                                property bool lit: !!desk.info.moving && desk.info.moving[jointRow.j]===(index===0?-1:1)
                                width:47;height:Math.min(35,desk.rowH-10);radius:5
                                color:lit?desk.teal:mouse.containsMouse&&mouse.enabled?"#dcf1ed":"#ffffff"
                                border.color:lit?desk.teal:desk.borderTone;opacity: desk.mode===0 || lit?1:0.5
                                Text { anchors.centerIn:parent; font.bold:true; font.pixelSize:15; color:parent.lit?"white":desk.ink
                                    text:index===0 ? "− "+desk.neg[jointRow.j] : "+ "+desk.pos[jointRow.j] }
                                MouseArea { id:mouse; anchors.fill:parent; hoverEnabled:true; enabled:desk.mode===0
                                    cursorShape:enabled?Qt.PointingHandCursor:Qt.ArrowCursor
                                    onPressed:ArmDesk.button(parent.k,true)
                                    onReleased:ArmDesk.button(parent.k,false)
                                    onCanceled:ArmDesk.button(parent.k,false)
                                    onExited:if(pressed)ArmDesk.button(parent.k,false) }
                            }
                        }
                    }
                    Rectangle { x:0; y:parent.height-4; height:2; width:parent.width
                        color:"#e5eaf1"
                        Rectangle { height:2; color:"#119484"; x:parent.width*0.5+Math.min(0,deg/span)*parent.width*0.5
                            width:Math.min(1,Math.abs(deg/span))*parent.width*0.5 }
                    }
                }
            }
        }
        Rectangle {
            width:parent.width; height:42; radius:6
            color:halt.containsMouse?"#ffe1dc":"#fff2ef"; border.color:"#e9bab3"
            Text { anchors.centerIn:parent; color:"#a02b20"; text:"■    Stop    ·    Space"; font.bold:true; font.pixelSize:15 }
            MouseArea {id:halt; anchors.fill:parent;hoverEnabled:true;cursorShape:Qt.PointingHandCursor;onClicked:ArmDesk.stopAll()}
        }
        Text {visible:desk.height>590; width:parent.width; font.pixelSize:12; color:"#58697a"; wrapMode:Text.WordWrap
            text:desk.mode===0?"Click and hold a key on this panel to move with the mouse.":"X moves the first joint. Y moves the second. F5 returns to keyboard."}
    }
}
