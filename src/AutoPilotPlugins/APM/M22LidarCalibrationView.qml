pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

ColumnLayout {
    id: root
    objectName: "m22LidarCalibrationView"
    required property var group
    required property var vehicle
    signal closeRequested()

    readonly property var cal: group ? group.lidarCalibration : null
    readonly property var nav: group ? group.navStatus : null
    readonly property int status: cal ? cal.state : 0
    readonly property bool switching: status === 5
    readonly property bool restoring: status === 6
    readonly property bool sampling: status >= 11 && status <= 14
    readonly property bool solving: status === 19
    readonly property int pose: sampling ? status - 10 : (status >= 1 && status <= 4 ? status : 0)
    readonly property bool success: !!cal && cal.outcome === 20
    readonly property bool failed: !!cal && cal.outcome === 21
    readonly property real tiltMag: cal && isFinite(cal.pitch) && isFinite(cal.roll)
                                   ? Math.hypot(cal.pitch, cal.roll) : NaN
    readonly property bool tiltInPose4Range: isFinite(tiltMag) && tiltMag >= 15 && tiltMag <= 65
    readonly property bool tiltTooSteepForLevel: isFinite(tiltMag) && tiltMag > 15
    readonly property real h: ScreenTools.defaultFontPixelHeight
    readonly property real gap: h * 0.5
    readonly property color accent: colors.globalTheme === QGCPalette.Dark ? "#76c8ff" : "#005e9d"
    readonly property color lidarColor: colors.globalTheme === QGCPalette.Dark ? "#ffb047" : "#c85600"
    readonly property color okGreen: colors.colorGreen
    readonly property color warnAmber: colors.globalTheme === QGCPalette.Dark ? "#f5c542" : "#8a5700"
    readonly property color errColor: colors.warningText
    readonly property var poseTitles: [
        qsTr("水平朝前"),
        qsTr("水平右转"),
        qsTr("水平掉头"),
        qsTr("抬头倾斜")
    ]
    readonly property var poseAngles: ["0°", "+90°", "180°", "+30°"]
    property bool _autoRefreshed: false

    spacing: gap * 0.75
    QGCPalette { id: colors; colorGroupEnabled: true }

    Component.onCompleted: {
        if (cal && cal.online && !cal.busy) {
            _autoRefreshed = true
            cal.refresh()
        }
    }

    Connections {
        target: root.cal
        function onChanged() {
            if (root.cal && root.cal.online && !root.cal.busy && !root.cal.resultsReady && !root._autoRefreshed) {
                root._autoRefreshed = true
                root.cal.refresh()
            } else if (!root.cal || !root.cal.online) {
                root._autoRefreshed = false
            }
        }
    }

    function number(value, digits, unit) {
        if (!isFinite(value)) return "—"
        return (Math.abs(value) < 0.5 * Math.pow(10, -digits) ? 0 : value).toFixed(digits) + unit
    }

    function poseGuidance() {
        if (!cal) return qsTr("等待连接")
        if (switching) {
            return qsTr("正在暂停机载 LIO2 并切换至双雷达校准模式，请稍候…")
        }
        if (restoring) {
            return qsTr("正在重启 FAST-LIO2 并加载外参，请放平机身并保持静止…")
        }
        if (failed && !cal.pending) {
            return qsTr("校准未通过门禁，旧外参保持不变。请检查质量条与日志后重新校准。")
        }
        if (success && !cal.busy) {
            if (nav && nav.calLoaded && nav.calVersion > 0) {
                return qsTr("校准通过门禁并已由 FAST-LIO2 加载确认（V%1），无需重启飞控。").arg(nav.calVersion)
            }
            return qsTr("校准通过门禁并已保存至 RK3588S，正在等待 FAST-LIO2 加载确认。")
        }
        if (solving) {
            return qsTr("四姿态采样完成，RK3588S 正在联合解算双雷达外参（约 5 秒）…")
        }
        if (sampling) {
            return qsTr("姿态 %1 静止采集中（5 秒），请勿移动机身。晃动会自动重新计时。").arg(pose)
        }
        if (pose === 4) {
            return tiltInPose4Range
                ? qsTr("第 4 步：当前总倾角 %1（已进入 15°–65° 目标区），稳住后点击确认采样。").arg(number(tiltMag, 1, "°"))
                : qsTr("第 4 步：垫高机头约 30°（总倾角需在 15°–65°，双雷达仍在机顶勿倒扣），稳住后确认。")
        }
        if (pose > 0) {
            return tiltTooSteepForLevel
                ? qsTr("第 %1 步：%2（%3），当前倾角 %4 > 15°，请先水平放稳后再确认。").arg(pose).arg(poseTitles[pose - 1]).arg(poseAngles[pose - 1]).arg(number(tiltMag, 1, "°"))
                : qsTr("第 %1 步：%2（%3），水平放稳后点击确认采样。").arg(pose).arg(poseTitles[pose - 1]).arg(poseAngles[pose - 1])
        }
        return qsTr("飞机上锁并确认双雷达与 PTP 锁相后点击“开始校准”。全程在机顶朝上状态下完成 4 个姿态。")
    }

    function resultsHeader() {
        if (failed) return qsTr("标定质量评估（未通过门禁，旧外参未改动）")
        if (success) return qsTr("本次标定质量评估（已保存至 RK3588S，无需重启飞控）")
        return qsTr("当前生效外参质量评估（已保存于 RK3588S）")
    }

    component StatusPill: Rectangle {
        id: pill
        required property string label
        required property bool ok
        property bool alert: false
        implicitHeight: root.h * 1.4
        implicitWidth: pillRow.implicitWidth + root.h * 0.85
        radius: implicitHeight / 2
        color: colors.windowShade
        border.width: 1
        border.color: pill.ok ? root.okGreen : (pill.alert ? root.errColor : colors.windowShadeDark)
        Row {
            id: pillRow
            anchors.centerIn: parent
            spacing: root.h * 0.32
            Rectangle {
                anchors.verticalCenter: parent.verticalCenter
                width: root.h * 0.46
                height: width
                radius: width / 2
                color: pill.ok ? root.okGreen : (pill.alert ? root.errColor : root.warnAmber)
            }
            QGCLabel {
                anchors.verticalCenter: parent.verticalCenter
                text: pill.label
                font.pointSize: ScreenTools.smallFontPointSize
            }
        }
    }

    component Reading: Column {
        id: reading
        required property string caption
        required property string value
        property color valueColor: colors.text
        Layout.fillWidth: true
        Layout.preferredWidth: 1
        spacing: root.h * 0.1
        QGCLabel {
            width: parent.width
            horizontalAlignment: Text.AlignHCenter
            text: reading.caption
            font.pointSize: ScreenTools.smallFontPointSize
            fontSizeMode: Text.HorizontalFit
            minimumPixelSize: 9
            elide: Text.ElideRight
        }
        QGCLabel {
            width: parent.width
            horizontalAlignment: Text.AlignHCenter
            text: reading.value
            color: reading.valueColor
            font.bold: true
            font.pointSize: ScreenTools.mediumFontPointSize
            fontSizeMode: Text.HorizontalFit
            minimumPixelSize: 11
        }
    }

    // Top-down view of M22 tricopter with dual front MID-360 LiDARs (poses 0 / +90 / 180 deg).
    component TopAirframe: Item {
        id: topFrame
        required property int yawDeg
        readonly property real u: Math.min(height, width) / 100
        readonly property color ink: colors.text
        Item {
            anchors.centerIn: parent
            width: 100
            height: 100
            scale: topFrame.u
            rotation: topFrame.yawDeg
            Canvas {
                id: noseCanvas
                anchors.fill: parent
                onPaint: {
                    const ctx = getContext("2d")
                    ctx.clearRect(0, 0, width, height)
                    ctx.fillStyle = root.accent
                    ctx.beginPath()
                    ctx.moveTo(50, 7)
                    ctx.lineTo(43, 18)
                    ctx.lineTo(57, 18)
                    ctx.closePath()
                    ctx.fill()
                }
                Connections {
                    target: root
                    function onAccentChanged() { noseCanvas.requestPaint() }
                }
            }
            Rectangle { x: 24; y: 34; width: 28; height: 4; radius: 2; rotation: 28; color: topFrame.ink }
            Rectangle { x: 48; y: 34; width: 28; height: 4; radius: 2; rotation: -28; color: topFrame.ink }
            Rectangle { x: 48; y: 54; width: 4; height: 30; radius: 2; color: topFrame.ink }
            Repeater {
                model: [
                    { cx: 20, cy: 30 },
                    { cx: 80, cy: 30 },
                    { cx: 50, cy: 84 }
                ]
                delegate: Rectangle {
                    required property var modelData
                    x: modelData.cx - 11
                    y: modelData.cy - 11
                    width: 22
                    height: 22
                    radius: 11
                    color: "transparent"
                    border.width: 2
                    border.color: topFrame.ink
                }
            }
            Rectangle { x: 40; y: 32; width: 20; height: 30; radius: 6; color: topFrame.ink }
            Rectangle { x: 35; y: 24; width: 10; height: 10; radius: 5; color: root.lidarColor; border.width: 1; border.color: colors.window }
            Rectangle { x: 55; y: 24; width: 10; height: 10; radius: 5; color: root.lidarColor; border.width: 1; border.color: colors.window }
        }
    }

    // Side view of M22 pitched nose-up (+30 deg) keeping both top-mounted MID-360s upright.
    component SideTiltAirframe: Item {
        id: sideFrame
        required property int pitchDeg
        readonly property real u: Math.min(height, width) / 100
        readonly property color ink: colors.text
        Item {
            anchors.centerIn: parent
            width: 100
            height: 100
            scale: sideFrame.u
            Rectangle { x: 10; y: 74; width: 80; height: 2; radius: 1; color: colors.windowShadeDark; opacity: 0.7 }
            Item {
                anchors.fill: parent
                rotation: -sideFrame.pitchDeg
                Rectangle { x: 16; y: 50; width: 64; height: 4; radius: 2; color: sideFrame.ink }
                Rectangle { x: 30; y: 42; width: 34; height: 16; radius: 5; color: sideFrame.ink }
                Rectangle { x: 34; y: 56; width: 3; height: 12; rotation: 16; color: sideFrame.ink }
                Rectangle { x: 55; y: 56; width: 3; height: 12; rotation: -16; color: sideFrame.ink }
                Rectangle { x: 26; y: 66; width: 42; height: 3; radius: 1; color: sideFrame.ink }
                Rectangle { x: 64; y: 36; width: 22; height: 3; radius: 2; color: sideFrame.ink }
                Rectangle { x: 12; y: 38; width: 20; height: 3; radius: 2; color: sideFrame.ink }
                Rectangle { x: 50; y: 31; width: 12; height: 11; radius: 3; color: root.lidarColor }
                Rectangle { x: 78; y: 49; width: 10; height: 6; radius: 3; color: root.accent }
            }
        }
    }

    // Compass-style green / yellow / red residual fitness gauge aligned to exact solver quality gates.
    component FitnessBar: ColumnLayout {
        id: bar
        required property string title
        required property real beforeVal
        required property real afterVal
        required property real greenMax
        required property real yellowMax
        required property real maxRange
        Layout.fillWidth: true
        spacing: root.h * 0.22

        RowLayout {
            Layout.fillWidth: true
            QGCLabel {
                Layout.fillWidth: true
                text: bar.title
                wrapMode: Text.Wrap
                font.bold: true
                font.pointSize: ScreenTools.smallFontPointSize
            }
            QGCLabel {
                text: qsTr("%1 → %2").arg(root.number(bar.beforeVal, 1, " mm")).arg(root.number(bar.afterVal, 1, " mm"))
                font.bold: true
                color: !isFinite(bar.afterVal) ? colors.text
                       : bar.afterVal <= bar.greenMax ? root.okGreen
                       : bar.afterVal <= bar.yellowMax ? root.warnAmber : root.errColor
            }
        }
        Item {
            Layout.fillWidth: true
            implicitHeight: root.h * 0.85
            Row {
                id: track
                anchors.fill: parent
                Rectangle {
                    width: parent.width * (bar.greenMax / bar.maxRange)
                    height: parent.height
                    color: "#2e9b4f"
                }
                Rectangle {
                    width: parent.width * ((bar.yellowMax - bar.greenMax) / bar.maxRange)
                    height: parent.height
                    color: "#d4a617"
                }
                Rectangle {
                    width: parent.width * ((bar.maxRange - bar.yellowMax) / bar.maxRange)
                    height: parent.height
                    color: "#c93b3b"
                }
            }
            Rectangle {
                visible: isFinite(bar.afterVal)
                height: track.height * 0.78
                width: height
                anchors.verticalCenter: track.verticalCenter
                x: Math.max(0, Math.min(track.width - width,
                    track.width * (Math.min(Math.max(bar.afterVal, 0.0), bar.maxRange) / bar.maxRange) - width / 2))
                radius: height / 2
                color: "white"
                border.width: 2
                border.color: "black"
            }
        }
        QGCLabel {
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            text: qsTr("优秀 ≤ %1 mm · 门禁 ≤ %2 mm · 超限 > %2 mm").arg(bar.greenMax).arg(bar.yellowMax)
            font.pointSize: ScreenTools.smallFontPointSize
            opacity: 0.78
        }
    }

    // Header row (always visible)
    RowLayout {
        Layout.fillWidth: true
        QGCLabel {
            Layout.fillWidth: true
            text: qsTr("双 MID-360 雷达 · 四姿态外参校准")
            elide: Text.ElideRight
            font.bold: true
            font.pointSize: ScreenTools.mediumFontPointSize
        }
        QGCButton {
            text: qsTr("刷新")
            enabled: !!root.cal && root.cal.online && !root.cal.pending && (!root.cal.busy || root.cal.stale)
            onClicked: root.cal.refresh()
        }
        QGCButton {
            text: qsTr("返回")
            enabled: !root.cal || !root.cal.busy || root.cal.stale
            onClicked: root.closeRequested()
        }
    }

    // Scrollable main content (keeps bottom controls reachable on G20 without scrolling!)
    QGCFlickable {
        id: scrollArea
        Layout.fillWidth: true
        Layout.fillHeight: true
        contentWidth: width
        contentHeight: content.implicitHeight + root.gap
        flickableDirection: Flickable.VerticalFlick
        clip: true

        ColumnLayout {
            id: content
            width: scrollArea.width - root.gap * 0.5
            spacing: root.gap

            QGCLabel {
                Layout.fillWidth: true
                wrapMode: Text.Wrap
                font.pointSize: ScreenTools.smallFontPointSize
                text: qsTr("橙色圆点为机顶前部两台 MID-360。请在有清晰墙面和天花板的室内进行，切勿倒扣机身。每姿态静止 5 秒，四步结束后由 RK3588S 自动解算并生效。")
            }

            // Hardware readiness pills
            Flow {
                Layout.fillWidth: true
                spacing: root.gap * 0.6
                StatusPill {
                    label: root.cal && root.cal.online ? qsTr("RK3588S 在线") : qsTr("RK3588S 离线")
                    ok: !!root.cal && root.cal.online
                    alert: !root.cal || !root.cal.online
                }
                StatusPill {
                    label: qsTr("左雷达 .105")
                    ok: !!root.cal && root.cal.leftOnline
                }
                StatusPill {
                    label: qsTr("右雷达 .141")
                    ok: !!root.cal && root.cal.rightOnline
                }
                StatusPill {
                    label: root.cal && root.cal.ptpLocked
                           ? qsTr("PTP 已锁 (%1)").arg(root.number(root.cal.syncUs, 0, " μs"))
                           : qsTr("PTP 未锁定")
                    ok: !!root.cal && root.cal.ptpLocked
                }
                StatusPill {
                    label: qsTr("机身静止")
                    ok: !!root.cal && root.cal.still
                }
                StatusPill {
                    label: !root.vehicle ? qsTr("飞控未知")
                           : (root.vehicle.armed ? qsTr("飞控已解锁") : qsTr("飞控已上锁"))
                    ok: !!root.vehicle && !root.vehicle.armed
                    alert: !root.vehicle || root.vehicle.armed
                }
                StatusPill {
                    label: !root.cal || !root.cal.online ? qsTr("外参：未知")
                           : (root.cal.calibratedActive
                              ? (root.nav && root.nav.calVersion > 0 ? qsTr("外参：已标定 V%1").arg(root.nav.calVersion) : qsTr("外参：已标定"))
                              : qsTr("外参：CAD 初值"))
                    ok: !!root.cal && root.cal.online && root.cal.calibratedActive
                }
            }

            // Responsive four-pose cards (4 across on desktop, 2x2 on narrow G20 screen)
            GridLayout {
                Layout.fillWidth: true
                columns: root.width < root.h * 34 ? 2 : 4
                columnSpacing: root.gap * 0.75
                rowSpacing: root.gap * 0.75
                Repeater {
                    model: 4
                    delegate: Rectangle {
                        id: card
                        required property int index
                        readonly property bool current: root.pose === index + 1
                        readonly property bool done: root.success || root.solving || (root.pose > index + 1)
                        readonly property color ink: done ? root.okGreen : current ? root.accent : colors.text
                        Layout.fillWidth: true
                        Layout.preferredWidth: 1
                        implicitHeight: poseCol.implicitHeight + root.gap * 1.4
                        radius: ScreenTools.defaultBorderRadius
                        color: colors.windowShade
                        border.width: current ? 2 : 0
                        border.color: root.accent

                        Column {
                            id: poseCol
                            anchors.centerIn: parent
                            width: parent.width - root.gap * 0.8
                            spacing: root.gap * 0.35
                            QGCLabel {
                                width: parent.width
                                horizontalAlignment: Text.AlignHCenter
                                text: (card.index + 1) + "  " + root.poseTitles[card.index]
                                font.bold: true
                                fontSizeMode: Text.HorizontalFit
                                minimumPixelSize: 10
                            }
                            Loader {
                                id: diagramLoader
                                width: parent.width
                                height: Math.max(root.h * 3.8, Math.min(root.h * 5.0, root.height * 0.16))
                                sourceComponent: card.index < 3 ? topDiagramComp : sideDiagramComp
                                readonly property int deg: [0, 90, 180, 30][card.index]
                                Component {
                                    id: topDiagramComp
                                    TopAirframe { yawDeg: diagramLoader.deg }
                                }
                                Component {
                                    id: sideDiagramComp
                                    SideTiltAirframe { pitchDeg: diagramLoader.deg }
                                }
                            }
                            QGCLabel {
                                width: parent.width
                                horizontalAlignment: Text.AlignHCenter
                                fontSizeMode: Text.HorizontalFit
                                minimumPixelSize: 9
                                color: card.ink
                                text: root.poseAngles[card.index] + " · " +
                                      (card.done ? qsTr("已完成")
                                       : !card.current ? qsTr("未完成")
                                       : root.cal && root.cal.stale ? qsTr("待恢复")
                                       : root.sampling ? qsTr("采样中") : qsTr("待确认"))
                            }
                        }
                    }
                }
            }

            // Live attitude & PTP readings row
            RowLayout {
                Layout.fillWidth: true
                spacing: root.gap * 0.5
                Reading {
                    caption: qsTr("俯仰 (抬头+)")
                    value: root.number(root.cal ? root.cal.pitch : NaN, 1, "°")
                }
                Reading {
                    caption: qsTr("滚转 (右倾+)")
                    value: root.number(root.cal ? root.cal.roll : NaN, 1, "°")
                }
                Reading {
                    caption: qsTr("总倾角")
                    value: root.number(root.tiltMag, 1, "°")
                    valueColor: root.pose === 4
                                ? (root.tiltInPose4Range ? root.okGreen : root.warnAmber)
                                : ((root.pose >= 1 && root.pose <= 3 && root.tiltTooSteepForLevel) ? root.errColor : colors.text)
                }
                Reading {
                    caption: qsTr("PTP 同步差")
                    value: root.number(root.cal ? root.cal.syncUs : NaN, 1, " μs")
                }
            }

            // Compass-style calibration quality panel
            Rectangle {
                objectName: "m22LidarResultsCard"
                visible: !!root.cal && root.cal.resultsReady
                Layout.fillWidth: true
                implicitHeight: resultsCol.implicitHeight + root.gap * 2
                radius: ScreenTools.defaultBorderRadius
                color: colors.windowShade
                border.width: 1
                border.color: root.failed ? root.errColor : root.okGreen

                ColumnLayout {
                    id: resultsCol
                    anchors.fill: parent
                    anchors.margins: root.gap
                    spacing: root.gap * 0.7

                    QGCLabel {
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                        text: root.resultsHeader()
                        font.bold: true
                        color: root.failed ? root.errColor : root.okGreen
                    }

                    FitnessBar {
                        title: qsTr("全姿态总体点面中位差")
                        beforeVal: root.cal ? root.cal.medBefore : NaN
                        afterVal: root.cal ? root.cal.medAfter : NaN
                        greenMax: 8
                        yellowMax: 10
                        maxRange: 20
                    }

                    FitnessBar {
                        title: qsTr("最差方向（侧墙重影）中位差")
                        beforeVal: root.cal ? root.cal.sideBefore : NaN
                        afterVal: root.cal ? root.cal.sideAfter : NaN
                        greenMax: 15
                        yellowMax: 20
                        maxRange: 35
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: root.gap * 0.5
                        Reading {
                            caption: qsTr("旋转修正 (≤5°)")
                            value: root.number(root.cal ? root.cal.rotDeg : NaN, 2, "°")
                            valueColor: root.cal && isFinite(root.cal.rotDeg)
                                        ? (root.cal.rotDeg <= 5.0 ? root.okGreen : root.errColor) : colors.text
                        }
                        Reading {
                            caption: qsTr("平移修正 (≤35mm)")
                            value: root.number(root.cal ? root.cal.transMm : NaN, 1, " mm")
                            valueColor: root.cal && isFinite(root.cal.transMm)
                                        ? (root.cal.transMm <= 35.0 ? root.okGreen : root.errColor) : colors.text
                        }
                        Reading {
                            caption: qsTr("重力夹角 (≤1°)")
                            value: root.number(root.cal ? root.cal.gravDeg : NaN, 2, "°")
                            valueColor: root.cal && isFinite(root.cal.gravDeg)
                                        ? (root.cal.gravDeg <= 1.0 ? root.okGreen : root.errColor) : colors.text
                        }
                    }
                }
            }

            QGCLabel {
                text: qsTr("板端校准消息")
                font.bold: true
            }

            Rectangle {
                Layout.fillWidth: true
                implicitHeight: Math.max(root.h * 3.6, logText.implicitHeight + root.gap * 1.6)
                radius: ScreenTools.defaultBorderRadius
                color: colors.windowShade
                QGCLabel {
                    id: logText
                    anchors.top: parent.top
                    anchors.left: parent.left
                    anchors.margins: root.gap * 0.8
                    width: parent.width - root.gap * 1.6
                    wrapMode: Text.Wrap
                    textFormat: Text.PlainText
                    font.pointSize: ScreenTools.smallFontPointSize
                    text: root.cal && root.cal.messages.length ? root.cal.messages.slice().reverse().join("\n")
                                                               : qsTr("等待 RK3588S 校准消息（M22 LidarCal:）")
                }
            }
        }
    }

    // Pinned bottom control bar (always visible without scrolling on both desktop and G20!)
    Rectangle {
        Layout.fillWidth: true
        implicitHeight: bottomCol.implicitHeight + root.gap * 1.4
        radius: ScreenTools.defaultBorderRadius
        color: colors.windowShade

        ColumnLayout {
            id: bottomCol
            anchors.fill: parent
            anchors.margins: root.gap * 0.7
            spacing: root.gap * 0.55

            // Progress bar
            RowLayout {
                Layout.fillWidth: true
                Rectangle {
                    Layout.fillWidth: true
                    implicitHeight: root.h * 0.48
                    radius: height / 2
                    color: colors.windowShadeDark
                    Rectangle {
                        height: parent.height
                        width: parent.width * Math.max(0, Math.min(100, root.cal ? root.cal.progress : 0)) / 100
                        radius: parent.radius
                        color: root.success ? root.okGreen : root.failed ? root.errColor : root.accent
                    }
                }
                QGCLabel {
                    Layout.minimumWidth: ScreenTools.defaultFontPixelWidth * 5
                    horizontalAlignment: Text.AlignRight
                    text: root.cal && root.cal.progress >= 0 ? Math.floor(root.cal.progress) + "%" : "—"
                }
            }

            // Dedicated current-pose guidance (never hidden by transient notices!)
            QGCLabel {
                Layout.fillWidth: true
                text: root.poseGuidance()
                wrapMode: Text.Wrap
                font.bold: true
                color: root.failed ? root.errColor : (root.success && !root.cal.busy ? root.okGreen : root.accent)
            }

            // Dedicated notice/warning line (block reasons, stillness alerts, ACK rejections)
            QGCLabel {
                Layout.fillWidth: true
                visible: !!root.cal && root.cal.notice.length > 0
                text: root.cal ? root.cal.notice : ""
                wrapMode: Text.Wrap
                font.pointSize: ScreenTools.smallFontPointSize
                color: root.warnAmber
            }

            // Large touch-friendly action buttons
            RowLayout {
                Layout.fillWidth: true
                spacing: root.gap * 0.75
                readonly property real btnH: ScreenTools.isMobile
                                             ? Math.max(ScreenTools.minTouchPixels, root.h * 2.2)
                                             : root.h * 1.9
                QGCButton {
                    objectName: "m22LidarStart"
                    Layout.fillWidth: true
                    Layout.minimumHeight: parent.btnH
                    text: root.success || root.failed ? qsTr("重新校准") : qsTr("开始校准")
                    enabled: !!root.cal && root.cal.canStart
                    primary: enabled
                    onClicked: root.cal.start()
                }
                QGCButton {
                    objectName: "m22LidarConfirm"
                    property int pressedPose: 0
                    Layout.fillWidth: true
                    Layout.minimumHeight: parent.btnH
                    text: root.pose > 0 ? qsTr("确认姿态 %1").arg(root.pose) : qsTr("确认采样")
                    enabled: !!root.cal && root.cal.canConfirm
                    primary: enabled
                    onPressed: pressedPose = root.pose
                    onClicked: {
                        const targetPose = pressedPose > 0 ? pressedPose : root.pose
                        pressedPose = 0
                        root.cal.confirm(targetPose)
                    }
                }
                QGCButton {
                    objectName: "m22LidarCancel"
                    Layout.fillWidth: true
                    Layout.minimumHeight: parent.btnH
                    text: qsTr("取消")
                    enabled: !!root.cal && root.cal.canCancel
                    onClicked: root.cal.cancel()
                }
            }
        }
    }
}
