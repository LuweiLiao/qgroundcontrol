import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

Item {
    id: control

    anchors.top: parent.top
    anchors.bottom: parent.bottom
    width: readout.width + ScreenTools.defaultFontPixelWidth * 2
    readonly property var aircraft: QGroundControl.multiVehicleManager.activeVehicle
    readonly property var tilt: aircraft && aircraft.factGroupNames.includes("m22") ? aircraft.getFactGroup("m22") : null
    property bool showIndicator: !!tilt && tilt.recognized
    readonly property bool live: showIndicator && tilt.telemetryAvailable
    readonly property real offset: live ? tilt.pitOff.rawValue : NaN
    readonly property real actual: live ? tilt.pitTrue.rawValue : NaN

    function degrees(value) {
        return isFinite(value) ? value.toFixed(1) + "°" : "—"
    }

    QGCPalette { id: tiltPalette; colorGroupEnabled: true }

    Column {
        id: readout
        anchors.centerIn: parent
        QGCLabel {
            text: control.live ? qsTr("实际 %1").arg(control.degrees(control.actual)) : qsTr("变姿数据中断")
            color: control.live ? tiltPalette.text : tiltPalette.colorOrange
            font.bold: true
        }
        QGCLabel {
            text: qsTr("指令 %1").arg(control.degrees(control.offset))
            font.pointSize: ScreenTools.smallFontPointSize
        }
    }
    MouseArea {
        anchors.fill: parent
        onClicked: mainWindow.showIndicatorDrawer(tiltPage, control)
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
                        label: qsTr("回零开关")
                        labelText: !control.live ? "—" : (panel.group.rtzCh.rawValue === 0 ? qsTr("低位") : qsTr("非低位或无效"))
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
