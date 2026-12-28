pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

Item {
    id: root

    required property var nav
    required property var vehicle

    anchors.top: parent.top
    anchors.bottom: parent.bottom
    objectName: "toolbar_m22NavIndicator"

    readonly property var hostWindow: root.Window.window
    readonly property bool expanded: !!hostWindow && hostWindow.width >= ScreenTools.defaultFontPixelWidth * 110
    readonly property int sev: nav ? nav.severityLevel : 0
    readonly property string modeShort: nav ? nav.shortModeLabel : qsTr("离线")
    readonly property bool fresh: !!nav && nav.statusFresh
    readonly property real h: ScreenTools.defaultFontPixelHeight

    width: badge.width

    QGCPalette { id: pal; colorGroupEnabled: true }

    readonly property color colOk: pal.colorGreen
    readonly property color colInit: pal.globalTheme === QGCPalette.Dark ? "#76c8ff" : "#0070b8"
    readonly property color colCal: pal.globalTheme === QGCPalette.Dark ? "#59b4ff" : "#0060a8"
    readonly property color colWarn: pal.colorOrange
    readonly property color colErr: pal.colorRed
    readonly property color colOff: pal.globalTheme === QGCPalette.Dark ? "#8b949e" : "#6e7781"

    function severityColor(level) {
        switch (level) {
            case 1: return colOk
            case 2: return colInit
            case 3: return colCal
            case 4: return colWarn
            case 5: return colErr
            default: return colOff
        }
    }

    function fmt(val, digits, suffix) {
        if (!isFinite(val)) return "—"
        return val.toFixed(digits) + suffix
    }

    function fmtInt(val, suffix) {
        if (val < 0) return "—"
        return val.toString() + suffix
    }

    function dotColor(ok, online) {
        if (!fresh) return colOff
        if (ok) return colOk
        return online ? colWarn : colErr
    }

    Rectangle {
        id: badge
        anchors.verticalCenter: parent.verticalCenter
        height: Math.min(parent.height - 4, root.h * 2.25)
        width: (root.expanded ? wideRow.implicitWidth : compactCol.implicitWidth) + root.h * 0.7
        radius: ScreenTools.defaultBorderRadius
        color: pal.windowShade
        border.width: 1.5
        border.color: root.severityColor(root.sev)

        // Compact 2-line badge for narrow G20 7-inch display (fixed TextMetrics width)
        Column {
            id: compactCol
            visible: !root.expanded
            anchors.centerIn: parent
            spacing: 0
            TextMetrics { id: topSample; font: topRowLbl.font; text: "机载 校准" }
            TextMetrics { id: botSample; font: botRowLbl.font; text: "左× 右× 授×" }
            width: Math.ceil(Math.max(topSample.advanceWidth, botSample.advanceWidth))

            QGCLabel {
                id: topRowLbl
                anchors.horizontalCenter: parent.horizontalCenter
                font.pointSize: ScreenTools.smallFontPointSize
                font.bold: true
                color: root.severityColor(root.sev)
                text: qsTr("机载 ") + root.modeShort
            }
            QGCLabel {
                id: botRowLbl
                anchors.horizontalCenter: parent.horizontalCenter
                font.pointSize: ScreenTools.smallFontPointSize
                text: {
                    if (!root.fresh) return "—  —  —"
                    const l = root.nav.leftOnline ? qsTr("左") : qsTr("左×")
                    const r = root.nav.rightOnline ? qsTr("右") : qsTr("右×")
                    const p = root.nav.ptpLocked ? qsTr("授") : qsTr("授×")
                    return l + " " + r + " " + p
                }
                color: (!root.fresh) ? root.colOff
                       : (root.nav.leftOnline && root.nav.rightOnline && root.nav.ptpLocked) ? root.colOk : root.colWarn
            }
        }

        // Expanded desktop readout for Ubuntu-Mech wide screen (fixed width per column)
        Row {
            id: wideRow
            visible: root.expanded
            anchors.centerIn: parent
            spacing: ScreenTools.defaultFontPixelWidth * 1.1

            Column {
                anchors.verticalCenter: parent.verticalCenter
                TextMetrics { id: rkSample; font: rkVal.font; text: "55°C" }
                TextMetrics { id: rkTitleSample; font: rkCap.font; text: "RK3588" }
                width: Math.ceil(Math.max(rkSample.advanceWidth, rkTitleSample.advanceWidth))
                QGCLabel {
                    id: rkCap
                    anchors.horizontalCenter: parent.horizontalCenter
                    font.pointSize: ScreenTools.smallFontPointSize
                    text: "RK3588"
                }
                QGCLabel {
                    id: rkVal
                    anchors.horizontalCenter: parent.horizontalCenter
                    font.pointSize: ScreenTools.smallFontPointSize
                    font.bold: true
                    color: root.nav && root.nav.rkOnline ? root.colOk : root.colOff
                    text: root.nav && root.nav.rkOnline
                          ? (isFinite(root.nav.rkTempC) ? Math.round(root.nav.rkTempC) + "°C" : qsTr("在线"))
                          : qsTr("离线")
                }
            }

            Repeater {
                model: [
                    { label: qsTr("左"),  ok: !!root.nav && root.nav.leftOnline,  warn: !!root.nav && root.nav.leftImuOk },
                    { label: qsTr("右"),  ok: !!root.nav && root.nav.rightOnline, warn: !!root.nav && root.nav.rightImuOk },
                    { label: "PTP",       ok: !!root.nav && root.nav.ptpLocked,   warn: !!root.nav && root.nav.ptpDaemonRunning }
                ]
                delegate: Column {
                    id: dotCol
                    required property var modelData
                    anchors.verticalCenter: parent.verticalCenter
                    spacing: 2
                    QGCLabel {
                        anchors.horizontalCenter: parent.horizontalCenter
                        font.pointSize: ScreenTools.smallFontPointSize
                        text: dotCol.modelData.label
                    }
                    Rectangle {
                        anchors.horizontalCenter: parent.horizontalCenter
                        width: root.h * 0.52
                        height: width
                        radius: width / 2
                        color: root.dotColor(dotCol.modelData.ok, dotCol.modelData.warn)
                    }
                }
            }

            Column {
                anchors.verticalCenter: parent.verticalCenter
                TextMetrics { id: lioSample; font: lioVal.font; text: "50 Hz" }
                TextMetrics { id: lioTitleSample; font: lioCap.font; text: "LIO2" }
                width: Math.ceil(Math.max(lioSample.advanceWidth, lioTitleSample.advanceWidth))
                QGCLabel {
                    id: lioCap
                    anchors.horizontalCenter: parent.horizontalCenter
                    font.pointSize: ScreenTools.smallFontPointSize
                    text: "LIO2"
                }
                QGCLabel {
                    id: lioVal
                    anchors.horizontalCenter: parent.horizontalCenter
                    font.pointSize: ScreenTools.smallFontPointSize
                    font.bold: true
                    color: root.severityColor(root.sev)
                    text: {
                        if (!root.fresh) return root.modeShort
                        if (root.nav.mode === 3 && isFinite(root.nav.lioHz)) {
                            return Math.round(root.nav.lioHz) + " Hz"
                        }
                        return root.modeShort
                    }
                }
            }
        }
    }

    MouseArea {
        anchors.fill: parent
        onClicked: if (root.hostWindow) root.hostWindow.showIndicatorDrawer(navPage, root)
    }

    Component {
        id: navPage
        ToolIndicatorPage {
            contentComponent: ColumnLayout {
                id: drawer
                readonly property var n: root.nav
                property bool showEvents: false
                spacing: ScreenTools.defaultFontPixelHeight * 0.45
                Layout.minimumWidth: ScreenTools.defaultFontPixelWidth * 38

                Component.onCompleted: {
                    if (n) n.requestRefresh(true)
                }

                // Keep detailed telemetry streaming while drawer is open; auto-stops when closed!
                Timer {
                    interval: 8000
                    repeat: true
                    running: !!drawer.n && drawer.n.supported
                    onTriggered: drawer.n.requestRefresh(true)
                }

                RowLayout {
                    Layout.fillWidth: true
                    QGCLabel {
                        Layout.fillWidth: true
                        text: qsTr("机载双雷达定位监控")
                        font.bold: true
                        font.pointSize: ScreenTools.mediumFontPointSize
                    }
                    QGCLabel {
                        text: drawer.n ? drawer.n.modeText : qsTr("未知")
                        font.bold: true
                        color: root.severityColor(drawer.n ? drawer.n.severityLevel : 0)
                    }
                }

                // Block 1: RK3588S Companion Computer
                SettingsGroupLayout {
                    heading: qsTr("RK3588S 机载计算机")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("工作模式")
                        labelText: drawer.n ? drawer.n.modeText : "—"
                    }
                    LabelledLabel {
                        label: qsTr("处理器温度 / CPU")
                        labelText: drawer.n ? (root.fmt(drawer.n.rkTempC, 1, " °C") + "  /  " + root.fmt(drawer.n.rkCpuPct, 0, " %")) : "—"
                    }
                    LabelledLabel {
                        label: qsTr("SSD 剩余空间")
                        labelText: drawer.n ? root.fmt(drawer.n.rkDiskGb, 1, " GB") : "—"
                    }
                    LabelledLabel {
                        label: qsTr("当前外参版本")
                        labelText: !drawer.n ? "—"
                                   : drawer.n.calVersion > 0
                                     ? qsTr("V%1 (%2)").arg(drawer.n.calVersion).arg(drawer.n.calLoaded ? qsTr("LIO2 已加载确认") : qsTr("等待加载确认"))
                                     : (drawer.n.calFileValid ? qsTr("已标定") : qsTr("未标定"))
                    }
                    LabelledLabel {
                        label: qsTr("校准解锁互锁")
                        labelText: drawer.n && drawer.n.calInterlockConfirmed ? qsTr("已锁定（禁止解锁）") : qsTr("未激活")
                    }
                }

                // Block 2: Dual MID-360 LiDARs (side-by-side L / R)
                SettingsGroupLayout {
                    heading: qsTr("双 MID-360 雷达与 PTP 授时")
                    Layout.fillWidth: true
                    GridLayout {
                        Layout.fillWidth: true
                        columns: 3
                        columnSpacing: ScreenTools.defaultFontPixelWidth * 1.5
                        rowSpacing: ScreenTools.defaultFontPixelHeight * 0.25

                        QGCLabel { text: ""; Layout.fillWidth: true }
                        QGCLabel { text: qsTr("左 (.105)"); font.bold: true; horizontalAlignment: Text.AlignRight }
                        QGCLabel { text: qsTr("右 (.141)"); font.bold: true; horizontalAlignment: Text.AlignRight }

                        QGCLabel { text: qsTr("雷达在线"); Layout.fillWidth: true }
                        QGCLabel {
                            text: !drawer.n || !drawer.n.statusFresh ? "—" : (drawer.n.leftOnline ? qsTr("在线") : qsTr("离线"))
                            color: !drawer.n || !drawer.n.statusFresh ? root.colOff : (drawer.n.leftOnline ? root.colOk : root.colErr)
                            font.bold: true
                        }
                        QGCLabel {
                            text: !drawer.n || !drawer.n.statusFresh ? "—" : (drawer.n.rightOnline ? qsTr("在线") : qsTr("离线"))
                            color: !drawer.n || !drawer.n.statusFresh ? root.colOff : (drawer.n.rightOnline ? root.colOk : root.colErr)
                            font.bold: true
                        }

                        QGCLabel { text: qsTr("内部 IMU"); Layout.fillWidth: true }
                        QGCLabel {
                            text: !drawer.n || !drawer.n.statusFresh ? "—" : (drawer.n.leftImuOk ? qsTr("正常") : qsTr("异常"))
                            color: !drawer.n || !drawer.n.statusFresh ? root.colOff : (drawer.n.leftImuOk ? root.colOk : root.colErr)
                        }
                        QGCLabel {
                            text: !drawer.n || !drawer.n.statusFresh ? "—" : (drawer.n.rightImuOk ? qsTr("正常") : qsTr("异常"))
                            color: !drawer.n || !drawer.n.statusFresh ? root.colOff : (drawer.n.rightImuOk ? root.colOk : root.colErr)
                        }

                        QGCLabel { text: qsTr("PTP 锁相"); Layout.fillWidth: true }
                        QGCLabel {
                            text: !drawer.n || !drawer.n.statusFresh ? "—" : (drawer.n.leftPtpOk ? qsTr("已锁") : qsTr("未锁"))
                            color: !drawer.n || !drawer.n.statusFresh ? root.colOff : (drawer.n.leftPtpOk ? root.colOk : root.colWarn)
                        }
                        QGCLabel {
                            text: !drawer.n || !drawer.n.statusFresh ? "—" : (drawer.n.rightPtpOk ? qsTr("已锁") : qsTr("未锁"))
                            color: !drawer.n || !drawer.n.statusFresh ? root.colOff : (drawer.n.rightPtpOk ? root.colOk : root.colWarn)
                        }

                        QGCLabel { text: qsTr("点云包率 (pkt/s)"); Layout.fillWidth: true }
                        QGCLabel { text: drawer.n ? root.fmt(drawer.n.leftPps, 0, "") : "—" }
                        QGCLabel { text: drawer.n ? root.fmt(drawer.n.rightPps, 0, "") : "—" }
                    }
                    LabelledLabel {
                        label: qsTr("授时服务 / 相对同步误差")
                        labelText: !drawer.n || !drawer.n.statusFresh ? "—"
                                   : (drawer.n.ptpDaemonRunning ? qsTr("运行") : qsTr("停止")) + "  /  " + root.fmt(drawer.n.syncUs, 1, " μs")
                    }
                    LabelledLabel {
                        label: qsTr("近 5 秒丢包/序号异常")
                        labelText: drawer.n ? root.fmtInt(drawer.n.drop5s, qsTr(" 包")) : "—"
                    }
                }

                // Block 3: FAST-LIO2 Localization
                SettingsGroupLayout {
                    heading: qsTr("FAST-LIO2 定位状态")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("初始化 / LIO2 发送")
                        labelText: !drawer.n || !drawer.n.statusFresh ? "—"
                                   : (drawer.n.lioInited ? qsTr("已完成") : qsTr("初始化中"))
                                     + "  /  " + (drawer.n.txActive ? qsTr("正常发送") : qsTr("未发送"))
                    }
                    LabelledLabel {
                        label: qsTr("里程计 / 发送频率")
                        labelText: drawer.n ? (root.fmt(drawer.n.lioHz, 1, " Hz") + "  /  " + root.fmt(drawer.n.lioTxHz, 1, " Hz")) : "—"
                    }
                    LabelledLabel {
                        label: qsTr("有效特征数 / 残差")
                        labelText: drawer.n ? (root.fmtInt(drawer.n.lioFeat, "") + "  /  " + root.fmt(drawer.n.lioResMm, 1, " mm")) : "—"
                    }
                    LabelledLabel {
                        label: qsTr("观测延迟 / 有效观测年龄")
                        labelText: drawer.n ? (root.fmt(drawer.n.lioDelayMs, 1, " ms") + "  /  " + root.fmtInt(drawer.n.lioAgeMs, " ms")) : "—"
                    }
                    LabelledLabel {
                        label: qsTr("重置次数 / 当前故障")
                        labelText: drawer.n ? (root.fmtInt(drawer.n.lioResetCount, "") + "  /  " + drawer.n.lioFaultText) : "—"
                    }
                }

                // Block 4: FCU EKF3 Active Source (compid=1 M22EkfSrc)
                SettingsGroupLayout {
                    heading: qsTr("飞控 EKF3 实际融合源")
                    Layout.fillWidth: true
                    LabelledLabel {
                        label: qsTr("主核心 / 活动源组")
                        labelText: !drawer.n || !drawer.n.ekfSrcFresh ? qsTr("未知（等待飞控回报）")
                                   : qsTr("核心 %1 · 源组 SRC%2%3").arg(drawer.n.ekfPrimaryCore).arg(drawer.n.ekfActiveSet)
                                     .arg(drawer.n.ekfCoreMismatch ? qsTr(" [多核不一致]") : "")
                    }
                    LabelledLabel {
                        label: qsTr("水平位置 / 水平速度")
                        labelText: !drawer.n || !drawer.n.ekfSrcFresh ? qsTr("未知")
                                   : drawer.n.ekfPosXyText + (drawer.n.ekfPosXyFused ? " ●" : " ○")
                                     + "  /  " + drawer.n.ekfVelXyText + (drawer.n.ekfVelXyFused ? " ●" : " ○")
                    }
                    LabelledLabel {
                        label: qsTr("实际高度 / 垂向速度")
                        labelText: !drawer.n || !drawer.n.ekfSrcFresh ? qsTr("未知")
                                   : drawer.n.ekfPosZText + (drawer.n.ekfHeightFallback ? qsTr(" [已回退]") : (drawer.n.ekfPosZFused ? " ●" : " ○"))
                                     + "  /  " + drawer.n.ekfVelZText + (drawer.n.ekfVelZFused ? " ●" : " ○")
                    }
                    LabelledLabel {
                        label: qsTr("航向 / EKF 原点")
                        labelText: !drawer.n || !drawer.n.ekfSrcFresh ? qsTr("未知")
                                   : drawer.n.ekfYawText + (drawer.n.ekfYawFused ? " ●" : " ○")
                                     + "  /  " + (drawer.n.ekfOriginValid ? qsTr("有效") : qsTr("未就绪"))
                    }
                    LabelledLabel {
                        label: qsTr("参数配置对照")
                        labelText: drawer.n ? qsTr("SRC1: %1 · SRC2: %2 · SRC3: %3").arg(drawer.n.src1ConfigText).arg(drawer.n.src2ConfigText).arg(drawer.n.src3ConfigText) : "—"
                    }
                }

                // Recent events drawer toggle
                Rectangle {
                    visible: drawer.showEvents
                    Layout.fillWidth: true
                    implicitHeight: Math.min(ScreenTools.defaultFontPixelHeight * 10, eventsText.implicitHeight + ScreenTools.defaultFontPixelHeight)
                    radius: ScreenTools.defaultBorderRadius
                    color: pal.windowShade
                    QGCFlickable {
                        anchors.fill: parent
                        anchors.margins: ScreenTools.defaultFontPixelHeight * 0.4
                        contentWidth: width
                        contentHeight: eventsText.implicitHeight
                        clip: true
                        QGCLabel {
                            id: eventsText
                            width: parent.width
                            wrapMode: Text.Wrap
                            textFormat: Text.PlainText
                            font.pointSize: ScreenTools.smallFontPointSize
                            text: drawer.n && drawer.n.recentEvents.length
                                  ? drawer.n.recentEvents.slice().reverse().join("\n")
                                  : qsTr("暂无导航与飞控事件")
                        }
                    }
                }

                // Safe bottom action row (read-only refresh & event viewer; NO dangerous in-flight reboot/src-switch!)
                RowLayout {
                    Layout.fillWidth: true
                    spacing: ScreenTools.defaultFontPixelWidth
                    QGCButton {
                        Layout.fillWidth: true
                        text: qsTr("刷新状态")
                        enabled: !!drawer.n && drawer.n.supported && !drawer.n.linkLost
                        onClicked: drawer.n.requestRefresh(true)
                    }
                    QGCButton {
                        Layout.fillWidth: true
                        text: drawer.showEvents ? qsTr("收起事件") : qsTr("最近事件 (%1)").arg(drawer.n ? drawer.n.recentEvents.length : 0)
                        onClicked: drawer.showEvents = !drawer.showEvents
                    }
                }
            }
        }
    }
}
