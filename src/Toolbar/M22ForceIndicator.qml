pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

Item {
    id: control
    objectName: "toolbar_m22ForceIndicator"
    required property var vehicle

    readonly property var group: vehicle && vehicle.factGroupNames.includes("m22") ? vehicle.getFactGroup("m22") : null
    readonly property var hostWindow: control.Window.window
    readonly property bool expanded: !!hostWindow && hostWindow.width >= ScreenTools.defaultFontPixelWidth * 110
    readonly property real h: ScreenTools.defaultFontPixelHeight

    visible: !!group && group.recognized
    implicitWidth: pill.width
    width: pill.width
    implicitHeight: parent ? parent.height : h * 2.4
    height: parent ? parent.height : h * 2.4

    QGCPalette { id: pal; colorGroupEnabled: true }

    readonly property color colOk: pal.colorGreen
    readonly property color colAct: pal.globalTheme === QGCPalette.Dark ? "#76c8ff" : "#0070b8"
    readonly property color colWarn: pal.colorOrange
    readonly property color colErr: pal.colorRed
    readonly property color colOff: pal.globalTheme === QGCPalette.Dark ? "#8b949e" : "#6e7781"

    function contactColor(level) {
        switch (level) {
            case 2: return colOk
            case 1: return colAct
            case 3: return colWarn
            case 4: return colErr
            default: return colOff
        }
    }

    function surfaceColor(sev) {
        switch (sev) {
            case 1: return colOk
            case 2: return colAct
            case 3: return colWarn
            default: return colOff
        }
    }

    function fmtNum(val, digits, suffix) {
        if (typeof val !== "number" || !Number.isFinite(val)) return "—"
        return (Math.abs(val) < Math.pow(10, -digits) * 0.5 ? (0).toFixed(digits) : val.toFixed(digits)) + suffix
    }

    function fmtSigned(val, digits, suffix) {
        if (typeof val !== "number" || !Number.isFinite(val)) return "—"
        if (Math.abs(val) < Math.pow(10, -digits) * 0.5) return (0).toFixed(digits) + suffix
        return (val > 0 ? "+" : "") + val.toFixed(digits) + suffix
    }

    readonly property int cLevel: group ? group.contactStateLevel : 0
    readonly property int sSev: group ? group.surfaceSeverity : 0
    readonly property color pillBorder: cLevel >= 3 ? contactColor(cLevel)
                                      : cLevel === 2 ? colOk
                                      : cLevel === 1 ? colAct
                                      : sSev > 0 ? surfaceColor(sSev) : colOff

    component TopCell: Column {
        id: cell
        required property string caption
        required property string valueText
        required property string sampleText
        property string captionSample: caption
        property color valueColor: pal.text
        anchors.verticalCenter: parent.verticalCenter
        width: Math.ceil(Math.max(valSample.advanceWidth, capSample.advanceWidth, valLbl.implicitWidth, capLbl.implicitWidth))

        TextMetrics { id: valSample; font: valLbl.font; text: cell.sampleText }
        TextMetrics { id: capSample; font: capLbl.font; text: cell.captionSample }

        QGCLabel {
            id: capLbl
            anchors.horizontalCenter: parent.horizontalCenter
            font.pointSize: ScreenTools.smallFontPointSize
            text: cell.caption
        }
        QGCLabel {
            id: valLbl
            anchors.horizontalCenter: parent.horizontalCenter
            font.bold: true
            color: cell.valueColor
            text: cell.valueText
        }
    }

    Rectangle {
        id: pill
        anchors.verticalCenter: parent.verticalCenter
        height: Math.min(parent.height - 4, control.h * 2.25)
        width: barRow.implicitWidth + control.h * 0.8
        radius: ScreenTools.defaultBorderRadius
        color: pal.windowShade
        border.width: 1.5
        border.color: control.pillBorder

        Row {
            id: barRow
            anchors.centerIn: parent
            spacing: ScreenTools.defaultFontPixelWidth * 1.2

            TopCell {
                caption: qsTr("接触状态")
                valueText: control.group ? control.group.contactStateText : qsTr("未激活")
                sampleText: qsTr("接触锁姿")
                valueColor: control.contactColor(control.cLevel)
            }

            TopCell {
                caption: qsTr("期望力")
                valueText: control.group && control.group.contactMode
                           ? control.fmtNum(control.group.cntFdes.rawValue, 2, " N") : "—"
                sampleText: "-99.99 N"
            }

            TopCell {
                caption: qsTr("当前力")
                valueText: control.group ? control.fmtNum(control.group.forceN.rawValue, 2, " N") : "—"
                sampleText: "-99.99 N"
            }

            TopCell {
                caption: control.group && control.group.surfaceFresh ? control.group.surfaceClassText : qsTr("目标曲率")
                captionSample: qsTr("边缘/台阶")
                valueText: control.group ? control.group.curvatureText : "—"
                sampleText: "6.67/m R15cm"
                valueColor: control.surfaceColor(control.sSev)
            }

            TopCell {
                visible: control.expanded
                caption: control.group && control.group.distanceText !== "—"
                         ? qsTr("面角·") + control.group.distanceText : qsTr("面倾角")
                captionSample: qsTr("面角·1.50m")
                valueText: control.group ? control.group.surfaceAngleText : "—"
                sampleText: "90.0°(俯)"
                valueColor: control.group && control.group.surfaceValid ? pal.text : control.colOff
            }

            TopCell {
                visible: control.expanded
                caption: qsTr("Δ俯/Δ偏")
                valueText: control.group ? control.group.alignDeltaText : "—"
                sampleText: "-15.0°/+15.0°"
                valueColor: control.group && control.group.surfaceAligned ? control.colOk
                            : (control.group && control.group.surfaceValid ? control.colAct : control.colOff)
            }
        }

        MouseArea {
            anchors.fill: parent
            onClicked: if (control.hostWindow) control.hostWindow.showIndicatorDrawer(surfaceDrawer, pill)
        }
    }

    Component {
        id: surfaceDrawer
        ToolIndicatorPage {
            contentComponent: ColumnLayout {
                readonly property var g: control.group
                spacing: ScreenTools.defaultFontPixelHeight * 0.5
                implicitWidth: ScreenTools.defaultFontPixelWidth * 36

                SettingsGroupLayout {
                    heading: qsTr("M22 接触作业状态")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("当前状态")
                        labelText: g ? g.contactStateText : "—"
                    }
                    LabelledLabel {
                        label: qsTr("期望力")
                        labelText: g && g.contactMode ? control.fmtNum(g.cntFdes.rawValue, 2, " N") : "—"
                    }
                    LabelledLabel {
                        label: qsTr("实测接触力")
                        labelText: g ? control.fmtNum(g.forceN.rawValue, 2, " N") : "—"
                    }
                }

                SettingsGroupLayout {
                    heading: g && g.nativeContactProtocol ? qsTr("目标表面法向与曲率（m22.xml #52202）") : qsTr("目标表面法向与曲率（兼容模式）")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("目标类型")
                        labelText: g ? g.surfaceClassText : "—"
                    }
                    LabelledLabel {
                        label: qsTr("主曲率 κ₁ / 次曲率 κ₂")
                        labelText: g && g.surfaceValid
                                   ? (control.fmtNum(g.alnK1.rawValue, 2, " /m") + "  /  " + control.fmtNum(g.alnK2.rawValue, 2, " /m"))
                                   : "—"
                    }
                    LabelledLabel {
                        label: qsTr("等效曲率半径 R")
                        labelText: g ? g.curvatureRadiusText : "—"
                    }
                    LabelledLabel {
                        label: qsTr("与水平面夹角（0°水平 / 90°竖直）")
                        labelText: g ? g.surfaceAngleText : "—"
                    }
                    LabelledLabel {
                        label: qsTr("目标法向仰角 θ*")
                        labelText: g && g.surfaceValid ? control.fmtSigned(g.alnAng.rawValue, 1, "°") : "—"
                    }
                    LabelledLabel {
                        label: qsTr("探杆尖距表面距离")
                        labelText: g ? g.distanceText : "—"
                    }
                    LabelledLabel {
                        label: qsTr("有效覆盖半径 r_patch")
                        labelText: g && g.surfaceFresh ? control.fmtNum(g.alnRp.rawValue, 2, " m") : "—"
                    }
                    LabelledLabel {
                        label: qsTr("管道横向偏心距")
                        labelText: g && g.surfaceClassCode === 4 && typeof g.alnLat.rawValue === "number" && Number.isFinite(g.alnLat.rawValue)
                                   ? control.fmtNum(g.alnLat.rawValue * 100.0, 1, " cm") : "—"
                    }
                }

                SettingsGroupLayout {
                    heading: qsTr("法向对正偏差")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("俯仰偏差 Δθ（正=需抬头）")
                        labelText: g && g.surfaceValid ? control.fmtSigned(g.alnDp.rawValue, 2, "°") : "—"
                    }
                    LabelledLabel {
                        label: qsTr("偏航偏差 Δψ（正=需右转）")
                        labelText: g && g.surfaceValid ? control.fmtSigned(g.alnDy.rawValue, 2, "°") : "—"
                    }
                    LabelledLabel {
                        label: qsTr("法向不确定度 σ̂")
                        labelText: g && g.surfaceFresh ? control.fmtNum(g.alnSig.rawValue, 2, "°") : "—"
                    }
                }
            }
        }
    }
}
