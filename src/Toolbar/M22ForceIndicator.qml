pragma ComponentBehavior: Bound

import QtQuick

import QGroundControl
import QGroundControl.Controls

Row {
    id: control
    objectName: "toolbar_m22ForceIndicator"
    required property var vehicle
    readonly property var group: vehicle && vehicle.factGroupNames.includes("m22") ? vehicle.getFactGroup("m22") : null
    visible: !!group && group.recognized
    spacing: ScreenTools.defaultFontPixelWidth * 1.5

    component ForceReading: Column {
        id: cell
        required property string caption
        required property real newtons
        width: Math.ceil(Math.max(sample.advanceWidth, title.implicitWidth, reading.implicitWidth))

        // Reserve room for the sign and both decimal places as the force changes.
        TextMetrics {
            id: sample
            font: reading.font
            text: "-99.99 N"
        }
        QGCLabel {
            id: title
            anchors.horizontalCenter: parent.horizontalCenter
            font.pointSize: ScreenTools.smallFontPointSize
            text: cell.caption
        }
        QGCLabel {
            id: reading
            anchors.horizontalCenter: parent.horizontalCenter
            font.bold: true
            text: isFinite(cell.newtons) ? (Math.abs(cell.newtons) < 0.005 ? "0.00" : cell.newtons.toFixed(2)) + " N" : "—"
        }
    }

    ForceReading {
        caption: qsTr("期望力")
        newtons: control.group && control.group.contactMode ? control.group.cntFdes.rawValue : NaN
    }
    ForceReading {
        caption: qsTr("当前力")
        newtons: control.group ? control.group.forceN.rawValue : NaN
    }
}
