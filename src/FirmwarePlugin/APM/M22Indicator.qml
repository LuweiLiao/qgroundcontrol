pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

Item {
    id: control

    anchors.top: parent.top
    anchors.bottom: parent.bottom
    objectName: "toolbar_m22Indicator"
    width: readout.width
    readonly property var aircraft: QGroundControl.multiVehicleManager.activeVehicle
    readonly property var tilt: aircraft && aircraft.factGroupNames.includes("m22") ? aircraft.getFactGroup("m22") : null
    property bool showIndicator: !!tilt && tilt.recognized
    readonly property bool live: showIndicator && tilt.telemetryAvailable
    readonly property real offset: live ? tilt.pitOff.rawValue : NaN
    readonly property real actual: live ? tilt.pitTrue.rawValue : NaN
    readonly property bool contactMode: showIndicator && tilt.contactMode
    readonly property real measuredForce: showIndicator ? tilt.forceN.rawValue : NaN
    readonly property real targetForce: contactMode ? tilt.cntFdes.rawValue : NaN

    readonly property var centered: live ? tilt.stickCentered : null
    readonly property int returnPwm: live ? tilt.returnSwitchPwm : 0
    readonly property bool atZero: live && offset === 0
    readonly property string stickText: centered === true ? qsTr("回中") : centered === false ? qsTr("未回中") : "—"
    readonly property string switchText: {
        if (!returnPwm || returnPwm >= 2100) return "—"
        if (returnPwm < 1500) return qsTr("低位")
        return returnPwm > 1800 ? qsTr("高位") : qsTr("中位")
    }

    function degrees(value) {
        if (!isFinite(value)) return "—"
        return (Math.abs(value) < 0.05 ? "0.0" : value.toFixed(1)) + "°"
    }

    function force(value) {
        if (!isFinite(value)) return "—"
        return Math.abs(value) < 0.005 ? "0.00" : value.toFixed(2)
    }

    function channelLabel(label, channel) {
        return channel > 0 ? label + " · CH" + channel : label
    }

    QGCPalette { id: tiltPalette; colorGroupEnabled: true }

    // Keep the touch target and adjacent battery indicator steady as values change.
    component Reading: Column {
        id: cell
        required property string caption
        required property string reading
        required property string sample
        property string captionSample: caption
        property color ink: tiltPalette.text
        anchors.verticalCenter: parent.verticalCenter
        width: Math.ceil(Math.max(sampleWidth.advanceWidth, titleWidth.advanceWidth))
        TextMetrics {
            id: sampleWidth
            font: valueLabel.font
            text: cell.sample
        }
        TextMetrics {
            id: titleWidth
            font: titleLabel.font
            text: cell.captionSample
        }
        QGCLabel {
            id: titleLabel
            anchors.horizontalCenter: parent.horizontalCenter
            text: cell.caption
            font.pointSize: ScreenTools.smallFontPointSize
        }
        QGCLabel {
            id: valueLabel
            anchors.horizontalCenter: parent.horizontalCenter
            text: cell.reading
            font.bold: true
            color: cell.ink
        }
    }

    Row {
        id: readout
        anchors.verticalCenter: parent.verticalCenter
        height: parent.height
        spacing: ScreenTools.defaultFontPixelWidth * 1.2

        M22NavIndicator {
            id: navBadge
            nav: control.tilt ? control.tilt.navStatus : null
            vehicle: control.aircraft
        }

        Item {
            id: tiltArea
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: tiltRow.width

            Row {
                id: tiltRow
                anchors.verticalCenter: parent.verticalCenter
                height: parent.height
                spacing: ScreenTools.defaultFontPixelWidth * 1.4

                Reading {
                    caption: control.live ? qsTr("实际") : qsTr("数据中断")
                    captionSample: qsTr("数据中断")
                    reading: control.degrees(control.actual)
                    sample: "-180.0°"
                    ink: control.live ? tiltPalette.text : tiltPalette.colorOrange
                }
                Reading {
                    caption: control.atZero ? qsTr("指令归零") : qsTr("指令")
                    captionSample: qsTr("指令归零")
                    reading: control.degrees(control.offset)
                    sample: "-120.0°"
                }
                Reading {
                    caption: qsTr("变姿杆")
                    reading: control.stickText
                    sample: qsTr("未回中")
                    ink: control.centered === true ? tiltPalette.colorGreen
                         : control.centered === false ? tiltPalette.colorRed : tiltPalette.colorOrange
                }
                Reading {
                    caption: qsTr("回零开关")
                    reading: control.switchText
                    sample: qsTr("低位")
                    ink: control.returnPwm > 0 && control.returnPwm < 1500 ? tiltPalette.text : tiltPalette.colorOrange
                }
            }

            MouseArea {
                anchors.fill: parent
                readonly property var hostWindow: control.Window.window
                onClicked: if (hostWindow) hostWindow.showIndicatorDrawer(tiltPage, tiltArea)
            }
        }
    }
    Component {
        id: tiltPage
        ToolIndicatorPage {
            contentComponent: ColumnLayout {
                id: panel
                property var selected: null
                readonly property var group: control.tilt
                readonly property bool ready: control.live && group && selected === control.aircraft && group.inhibit === ""
                readonly property real limit: group ? group.maxAngle : 0
                readonly property real rateLimit: group ? group.maxRate : 0
                Component.onCompleted: selected = control.aircraft
                onReadyChanged: if (!ready) confirm.checked = false
                spacing: ScreenTools.defaultFontPixelHeight / 2

                SettingsGroupLayout {
                    visible: control.contactMode || isFinite(control.measuredForce)
                    heading: qsTr("轴向接触力（压墙为正）")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("期望力 (N)")
                        labelText: control.force(control.targetForce)
                    }
                    LabelledLabel {
                        label: qsTr("当前力 (N)")
                        labelText: control.force(control.measuredForce)
                    }
                }

                SettingsGroupLayout {
                    heading: qsTr("M22 变姿")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("实际俯仰角")
                        labelText: control.degrees(control.actual)
                    }
                    LabelledLabel {
                        label: qsTr("变姿指令角")
                        labelText: control.degrees(control.offset)
                    }
                    LabelledLabel {
                        label: qsTr("实际角 − 指令角")
                        labelText: control.degrees(control.actual - control.offset)
                    }
                    LabelledLabel {
                        label: control.channelLabel(qsTr("变姿杆"), panel.group ? panel.group.pitchChannel : 0)
                        labelText: control.stickText
                    }
                    LabelledLabel {
                        label: control.channelLabel(qsTr("回零开关"), panel.group ? panel.group.returnChannel : 0)
                        labelText: control.switchText
                    }
                    QGCCheckBox {
                        text: qsTr("变姿时每 3 秒播报角度")
                        checked: !!panel.group && panel.group.announce
                        onClicked: if (panel.group) panel.group.announce = checked
                    }
                }
                SettingsGroupLayout {
                    heading: qsTr("目标角度 %1").arg(control.degrees(angle.value))
                    Layout.fillWidth: true
                    QGCSlider {
                        id: angle
                        Layout.fillWidth: true
                        from: -panel.limit
                        to: panel.limit
                        stepSize: 1
                        showBoundaryValues: true
                        Component.onCompleted: value = control.live ? Math.round(control.offset) : 0
                        onMoved: confirm.checked = false
                    }
                    QGCCheckBox {
                        id: customRate
                        text: checked ? qsTr("指定速率 %1 °/s").arg(rate.value.toFixed(1))
                                      : qsTr("使用飞控默认速率 %1 °/s").arg(panel.rateLimit.toFixed(1))
                        onToggled: confirm.checked = false
                    }
                    QGCSlider {
                        id: rate
                        Layout.fillWidth: true
                        visible: customRate.checked
                        from: 0.1
                        to: Math.max(0.1, panel.rateLimit)
                        stepSize: 0.1
                        value: Math.min(5, to)
                        onMoved: confirm.checked = false
                    }
                    QGCLabel {
                        visible: text.length > 0
                        text: panel.selected !== control.aircraft ? qsTr("飞机已切换，请重新打开面板")
                             : panel.group ? panel.group.inhibit : qsTr("等待遥测")
                        color: tiltPalette.colorOrange
                        Layout.fillWidth: true
                        wrapMode: Text.WordWrap
                    }
                    QGCCheckBox {
                        id: confirm
                        enabled: panel.ready
                        text: qsTr("确认目标角度和速率")
                    }
                    QGCButton {
                        Layout.fillWidth: true
                        enabled: panel.ready && confirm.checked
                        text: qsTr("发送变姿指令")
                        onClicked: {
                            confirm.checked = false
                            if (panel.ready) panel.group.requestTilt(angle.value, customRate.checked ? rate.value : 0)
                        }
                    }
                    QGCLabel {
                        Layout.fillWidth: true
                        wrapMode: Text.WordWrap
                        text: panel.group ? panel.group.progress : ""
                        visible: text.length > 0
                    }
                }
            }
        }
    }
}
