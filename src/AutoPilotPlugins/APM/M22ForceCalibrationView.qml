pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

QGCFlickable {
    id: root
    objectName: "m22ForceCalibrationView"
    required property var group
    required property var panelController
    signal closeRequested()

    readonly property var cal: group ? group.forceCalibration : null
    readonly property int status: cal ? cal.state : 0
    readonly property bool sampling: status >= 11 && status <= 13
    readonly property int pose: sampling ? status - 10 : status >= 1 && status <= 3 ? status : 0
    readonly property bool success: !!cal && cal.outcome === 20
    readonly property bool failed: !!cal && cal.outcome === 21
    readonly property real h: ScreenTools.defaultFontPixelHeight
    readonly property real gap: h * 0.55
    readonly property color accent: colors.globalTheme === QGCPalette.Dark ? "#76c8ff" : "#005e9d"
    readonly property color probe: colors.globalTheme === QGCPalette.Dark ? "#ffb047" : "#b44c00"
    readonly property var poses: [qsTr("水平放置"), qsTr("接触头朝上"), qsTr("接触头朝下")]
    contentWidth: width
    contentHeight: content.implicitHeight + gap
    flickableDirection: Flickable.VerticalFlick
    QGCPalette { id: colors; colorGroupEnabled: true }

    function number(value, digits, unit) {
        if (!isFinite(value)) return "—"
        return (Math.abs(value) < 0.5 * Math.pow(10, -digits) ? 0 : value).toFixed(digits) + unit
    }

    function instruction() {
        if (!cal) return qsTr("等待连接")
        if (failed && !cal.pending) return qsTr("校准失败。请查看下方飞控消息，排除问题后重新开始。") + (cal.notice ? " " + cal.notice : "")
        if (cal.notice) return cal.notice
        if (success) return qsTr("校准成功，飞控已保存参数。缓慢倾斜机身，检查空载补偿力是否接近 0 N。")
        if (sampling) return qsTr("第 %1 步采样中，请保持静止。晃动会使本步重新计时。").arg(pose)
        if (pose) return qsTr("第 %1 步，%2，扶稳后确认采样。").arg(pose).arg(poses[pose - 1])
        return qsTr("飞机上锁后开始。三次采样结束，飞控会自动计算并保存参数。")
    }

    component Reading: Column {
        id: reading
        required property string caption
        required property string value
        Layout.fillWidth: true
        Layout.preferredWidth: 1
        spacing: root.h * 0.12
        QGCLabel {
            anchors.horizontalCenter: parent.horizontalCenter
            text: reading.caption
            font.pointSize: ScreenTools.smallFontPointSize
        }
        QGCLabel {
            anchors.horizontalCenter: parent.horizontalCenter
            text: reading.value
            font.bold: true
            font.pointSize: ScreenTools.mediumFontPointSize
        }
    }

    // Side view. Rotate the whole airframe and the highlighted probe together.
    component Airframe: Item {
        id: airframe
        required property int angle
        readonly property real u: Math.min(height, width) / 100
        readonly property color ink: colors.text
        Item {
            anchors.centerIn: parent
            width: 100
            height: 100
            scale: airframe.u
            rotation: -airframe.angle
            Rectangle { x: 12; y: 48; width: 49; height: 4; radius: 2; color: airframe.ink }
            Rectangle { x: 24; y: 41; width: 29; height: 17; radius: 5; color: airframe.ink }
            Rectangle { x: 31; y: 44; width: 15; height: 4; radius: 2; color: colors.windowShade }
            Repeater {
                model: [15, 59]
                delegate: Item {
                    required property int modelData
                    x: modelData
                    y: 50
                    Rectangle { x: -3; y: -13; width: 6; height: 14; radius: 2; color: airframe.ink }
                    Rectangle { x: -11; y: -17; width: 22; height: 3; radius: 2; color: airframe.ink }
                }
            }
            Rectangle { x: 26; y: 54; width: 3; height: 12; rotation: 18; color: airframe.ink }
            Rectangle { x: 47; y: 54; width: 3; height: 12; rotation: -18; color: airframe.ink }
            Rectangle { x: 20; y: 64; width: 36; height: 3; radius: 1; color: airframe.ink }
            Rectangle { x: 53; y: 48; width: 35; height: 4; color: root.probe }
            Rectangle { x: 84; y: 43; width: 6; height: 14; radius: 2; color: root.probe }
            Rectangle { x: 92; y: 46; width: 8; height: 8; radius: 4; color: root.probe }
        }
    }

    ColumnLayout {
        id: content
        width: root.width - root.gap
        spacing: root.gap
        RowLayout {
            Layout.fillWidth: true
            QGCLabel {
                Layout.fillWidth: true
                text: qsTr("力传感器 · 三姿态校准")
                font.bold: true
                font.pointSize: ScreenTools.mediumFontPointSize
            }
            QGCButton {
                text: qsTr("返回")
                enabled: !root.cal || !root.cal.busy || root.cal.stale
                onClicked: root.closeRequested()
            }
        }
        QGCLabel {
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            text: qsTr("橙色标记为接触头。请让接触头悬空，不碰任何物体。每个姿态静止约 3 秒，无需精确对准 90°。")
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: root.gap
            Repeater {
                model: 3
                delegate: Rectangle {
                    id: card
                    required property int index
                    readonly property bool current: root.pose === index + 1
                    readonly property bool done: root.success || (root.pose > index + 1)
                    readonly property color ink: done ? colors.colorGreen : current ? root.accent : colors.text
                    Layout.fillWidth: true
                    Layout.preferredWidth: 1
                    implicitHeight: poseColumn.implicitHeight + 2 * root.gap
                    radius: ScreenTools.defaultBorderRadius
                    color: colors.windowShade
                    border.width: current ? 2 : 0
                    border.color: root.accent
                    Column {
                        id: poseColumn
                        anchors.centerIn: parent
                        width: parent.width - root.gap
                        spacing: root.gap * 0.5
                        QGCLabel {
                            width: parent.width
                            horizontalAlignment: Text.AlignHCenter
                            text: (card.index + 1) + "  " + root.poses[card.index]
                            font.bold: true
                            fontSizeMode: Text.HorizontalFit
                            minimumPixelSize: 10
                        }
                        Airframe {
                            angle: [0, 90, -90][card.index]
                            height: Math.min(root.h * 5.6, root.height * 0.18)
                            width: parent.width
                        }
                        QGCLabel {
                            anchors.horizontalCenter: parent.horizontalCenter
                            color: card.ink
                            text: ["0°", "+90°", "−90°"][card.index] + "   " +
                                  (card.done ? qsTr("已完成") : !card.current ? qsTr("未完成")
                                   : root.cal && root.cal.stale ? qsTr("待恢复")
                                   : root.sampling ? qsTr("采样中") : qsTr("待确认"))
                        }
                    }
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Reading {
                caption: qsTr("机身俯仰角")
                value: root.number(root.cal ? root.cal.pitch : NaN, 1, "°")
            }
            Reading {
                caption: qsTr("补偿力")
                value: root.number(root.group ? root.group.forceN.rawValue : NaN, 3, " N")
            }
            Reading {
                caption: qsTr("原始力（补偿前）")
                value: root.number(root.group ? root.group.frcRaw.rawValue : NaN, 3, " N")
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Rectangle {
                Layout.fillWidth: true
                implicitHeight: root.h * 0.45
                radius: height / 2
                color: colors.windowShadeDark
                Rectangle {
                    height: parent.height
                    width: parent.width * Math.max(0, root.cal ? root.cal.progress : 0) / 100
                    radius: parent.radius
                    color: root.success ? colors.colorGreen : root.accent
                }
            }
            QGCLabel {
                Layout.minimumWidth: ScreenTools.defaultFontPixelWidth * 5
                horizontalAlignment: Text.AlignRight
                text: root.cal && root.cal.progress >= 0 ? Math.floor(root.cal.progress) + "%" : "—"
            }
        }
        QGCLabel {
            Layout.fillWidth: true
            text: root.instruction()
            wrapMode: Text.Wrap
            font.bold: true
            color: root.failed ? colors.warningText : root.accent
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: root.gap
            QGCButton {
                objectName: "m22ForceStart"
                Layout.fillWidth: true
                text: root.success || root.failed ? qsTr("重新校准") : qsTr("开始校准")
                enabled: !!root.cal && root.cal.canStart
                primary: enabled
                onClicked: root.cal.start()
            }
            QGCButton {
                objectName: "m22ForceConfirm"
                property int pressedPose: 0
                Layout.fillWidth: true
                text: qsTr("确认当前姿态采样")
                enabled: !!root.cal && root.cal.canConfirm
                primary: enabled
                onPressed: pressedPose = root.pose
                onClicked: root.cal.confirm(pressedPose)
            }
            QGCButton {
                objectName: "m22ForceCancel"
                Layout.fillWidth: true
                text: qsTr("取消")
                enabled: !!root.cal && root.cal.canCancel
                onClicked: root.cal.cancel()
            }
        }
        RowLayout {
            visible: root.success && !!root.cal && root.cal.resultsReady
            Layout.fillWidth: true
            Repeater {
                model: ["TTLT_FRC_OFS", "TTLT_FRC_MASS", "TTLT_FRC_BZ"]
                delegate: Reading {
                    required property string modelData
                    required property int index
                    readonly property var fact: root.panelController.getParameterFact(-1, modelData, false)
                    caption: [qsTr("零偏"), qsTr("轴向质量"), qsTr("横向补偿")][index] + " · " + modelData
                    value: root.number(fact ? fact.rawValue : NaN, 4, index ? " kg" : " N")
                }
            }
        }
        QGCButton {
            visible: root.success && !!root.cal && !root.cal.resultsReady
            text: qsTr("等待读回参数，点击重新读取")
            onClicked: root.cal.refreshResults()
        }
        QGCLabel {
            text: qsTr("校准消息")
            font.bold: true
        }
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: Math.max(root.h * 3.8, logText.implicitHeight + root.gap * 2)
            radius: ScreenTools.defaultBorderRadius
            color: colors.windowShade
            QGCLabel {
                id: logText
                anchors.top: parent.top
                anchors.left: parent.left
                anchors.margins: root.gap
                width: parent.width - root.gap * 2
                wrapMode: Text.Wrap
                textFormat: Text.PlainText
                font.pointSize: ScreenTools.defaultFontPointSize
                text: root.cal && root.cal.messages.length ? root.cal.messages.slice().reverse().join("\n")
                                                           : qsTr("等待飞控消息")
            }
        }
    }
}
