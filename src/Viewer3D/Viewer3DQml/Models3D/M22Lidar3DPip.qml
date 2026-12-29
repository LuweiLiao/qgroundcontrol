import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Window
import QtQuick3D

import QGroundControl
import QGroundControl.Controls
import QGroundControl.Viewer3D

Item {
    id: root

    property var vehicle: null
    property Item cameraPipItem: null
    property real topSafeMargin: ScreenTools.defaultFontPixelHeight * 3.5
    property real edgeMargin: ScreenTools.defaultFontPixelWidth * 0.75

    // Public state exposed for FlyView insets / gesture isolation / debugging
    readonly property bool isExpanded: _expanded
    readonly property bool isFullScreen: _expanded && _fullScreen
    readonly property bool touchActive: _expanded && (_orbitTouchActive || _pinchActive)
    readonly property bool streamOnline: stream.online

    property bool _orbitTouchActive: false
    property bool _pinchActive: false

    readonly property string _expandedKey: "M22Lidar3DPipExpanded"
    readonly property string _fineKey: "M22Lidar3DPipFineQuality"
    readonly property string _hideCeilKey: "M22Lidar3DPipHideCeiling"

    property bool _expanded: QGroundControl.loadBoolGlobalSetting(_expandedKey, true)
    property bool _fullScreen: false
    property bool _hasCustomPos: false
    property real _customX: 0
    property real _customY: 0

    // Orbit camera state (world-up +Y, aircraft nose -Z)
    property real _camYawDeg: -42
    property real _camPitchDeg: 30
    property real _camDist: 2.25
    property bool _followVehicle: true
    property vector3d _freePivot: Qt.vector3d(0, 0, 0)

    readonly property real _dprScale: Math.max(1.0, Math.min(2.5, Screen.devicePixelRatio || 1.0))
    readonly property real _pipWidth: Math.round(Math.max(236, Math.min(parent ? parent.width * 0.30 : 320, 420)))
    readonly property real _pipHeight: Math.round(_pipWidth * 0.68)

    readonly property real _defaultPipX: {
        if (!parent) return edgeMargin
        if (cameraPipItem && cameraPipItem.visible) {
            return Math.min(parent.width - _pipWidth - edgeMargin,
                            cameraPipItem.x + cameraPipItem.width + edgeMargin)
        }
        return edgeMargin
    }
    readonly property real _defaultPipY: parent ? (parent.height - _pipHeight - edgeMargin) : edgeMargin

    readonly property real _collapsedX: {
        if (!parent) return edgeMargin
        if (cameraPipItem && cameraPipItem.visible) {
            return Math.min(parent.width - collapsedPill.width - edgeMargin,
                            cameraPipItem.x + cameraPipItem.width + edgeMargin)
        }
        return edgeMargin
    }
    readonly property real _collapsedY: parent ? (parent.height - collapsedPill.height - edgeMargin) : edgeMargin

    readonly property var _m22: vehicle && vehicle.factGroupNames && vehicle.factGroupNames.includes("m22")
                                ? vehicle.getFactGroup("m22") : null
    readonly property real _armTiltDeg: {
        if (_m22 && _m22.pitTrue && isFinite(_m22.pitTrue.rawValue)) return _m22.pitTrue.rawValue
        if (_m22 && _m22.pitOff && isFinite(_m22.pitOff.rawValue)) return _m22.pitOff.rawValue
        return 0
    }

    readonly property vector3d _pivotPos: _followVehicle && stream.hasPose ? stream.vehiclePos : _freePivot

    anchors.fill: parent
    z: _fullScreen ? (QGroundControl.zOrderWidgets + 25) : (QGroundControl.zOrderWidgets + 5)

    M22LidarStreamController {
        id: stream
        active: root.visible && root._expanded
        fineQuality: QGroundControl.loadBoolGlobalSetting(root._fineKey, false)
        hideCeiling: QGroundControl.loadBoolGlobalSetting(root._hideCeilKey, false)
    }

    function _setExpanded(val) {
        _expanded = val
        if (!val) {
            _fullScreen = false
        }
        QGroundControl.saveBoolGlobalSetting(_expandedKey, val)
    }

    function _toggleFine() {
        stream.fineQuality = !stream.fineQuality
        QGroundControl.saveBoolGlobalSetting(_fineKey, stream.fineQuality)
    }

    function _toggleHideCeiling() {
        stream.hideCeiling = !stream.hideCeiling
        QGroundControl.saveBoolGlobalSetting(_hideCeilKey, stream.hideCeiling)
    }

    function _setPreset(mode) {
        _followVehicle = true
        if (mode === "follow") {
            _camYawDeg = -42
            _camPitchDeg = 30
            _camDist = 2.25
        } else if (mode === "top") {
            _camYawDeg = 0
            _camPitchDeg = 84
            _camDist = 4.8
        } else if (mode === "side") {
            _camYawDeg = 90
            _camPitchDeg = 6
            _camDist = 2.2
        }
    }

    function _fmtPts(n) {
        if (n >= 10000) return (n / 1000.0).toFixed(1) + "k"
        if (n >= 1000) return (n / 1000.0).toFixed(2) + "k"
        return String(n)
    }

    // -------------------------------------------------------------------------
    // 1. Collapsed pill button (0 kbps, 0 GPU when collapsed)
    // -------------------------------------------------------------------------
    Rectangle {
        id: collapsedPill
        visible: !root._expanded
        x: root._collapsedX
        y: root._collapsedY
        width: pillRow.implicitWidth + 18
        height: Math.max(30, ScreenTools.defaultFontPixelHeight * 1.9)
        radius: height / 2
        color: Qt.rgba(0.055, 0.082, 0.125, 0.88)
        border.color: Qt.rgba(0.36, 0.65, 1.0, 0.55)
        border.width: 1

        RowLayout {
            id: pillRow
            anchors.centerIn: parent
            spacing: 6

            Rectangle {
                width: 8
                height: 8
                radius: 4
                color: "#58a6ff"
            }

            QGCLabel {
                text: qsTr("3D 点云")
                font.pointSize: ScreenTools.smallFontPointSize
                font.bold: true
                color: "#e6edf3"
            }
        }

        MouseArea {
            anchors.fill: parent
            cursorShape: Qt.PointingHandCursor
            onClicked: root._setExpanded(true)
        }
    }

    // -------------------------------------------------------------------------
    // 2. Expanded 3D PiP / Fullscreen container
    // -------------------------------------------------------------------------
    Rectangle {
        id: panel
        visible: root._expanded
        clip: true
        radius: root._fullScreen ? 8 : 10
        color: "#0b1017"
        border.color: stream.online ? Qt.rgba(0.34, 0.68, 1.0, 0.65) : Qt.rgba(0.55, 0.62, 0.72, 0.45)
        border.width: 1.5

        x: root._fullScreen
           ? root.edgeMargin
           : (root._hasCustomPos
              ? Math.max(root.edgeMargin, Math.min(root.width - width - root.edgeMargin, root._customX))
              : root._defaultPipX)
        y: root._fullScreen
           ? root.topSafeMargin
           : (root._hasCustomPos
              ? Math.max(root.topSafeMargin, Math.min(root.height - height - root.edgeMargin, root._customY))
              : root._defaultPipY)
        width: root._fullScreen ? Math.max(200, root.width - 2 * root.edgeMargin) : root._pipWidth
        height: root._fullScreen ? Math.max(200, root.height - root.topSafeMargin - root.edgeMargin) : root._pipHeight

        // Block any leaked clicks/touches/pinches from reaching FlyViewMap behind the panel
        MouseArea {
            anchors.fill: parent
            acceptedButtons: Qt.AllButtons
            preventStealing: true
            onPressed: (mouse) => { mouse.accepted = true }
            onWheel: (wheel) => { wheel.accepted = true }
        }

        PinchHandler {
            target: null
            grabPermissions: PointerHandler.TakeOverForbidden
        }

        // Lazy-loaded GPU 3D viewport (destroyed cleanly when collapsed)
        Loader {
            id: view3dLoader
            anchors.fill: parent
            active: root.visible && root._expanded

            sourceComponent: View3D {
                id: view3d
                anchors.fill: parent
                camera: cam3d
                Component.onCompleted: stream.refreshGeometries()

                environment: SceneEnvironment {
                    backgroundMode: SceneEnvironment.Color
                    clearColor: "#0b1017"
                    antialiasingMode: SceneEnvironment.NoAA
                }

                // Studio two-sided lighting for M22 airframe + probe model
                DirectionalLight {
                    eulerRotation: Qt.vector3d(-48, -32, 0)
                    brightness: 1.45
                    ambientColor: Qt.rgba(0.42, 0.45, 0.50, 1.0)
                }

                DirectionalLight {
                    eulerRotation: Qt.vector3d(32, 145, 0)
                    brightness: 0.78
                }

                // Orbit camera rig (world-Y yaw -> local-X pitch -> +Z offset looking at -Z)
                Node {
                    id: yawNode
                    position: root._pivotPos
                    eulerRotation: Qt.vector3d(0, root._camYawDeg, 0)

                    Node {
                        id: pitchNode
                        eulerRotation: Qt.vector3d(-root._camPitchDeg, 0, 0)

                        PerspectiveCamera {
                            id: cam3d
                            position: Qt.vector3d(0, 0, root._camDist)
                            clipNear: 0.04
                            clipFar: 180.0
                            fieldOfView: 48
                        }
                    }
                }

                // Subtle 1 m reference floor grid
                Model {
                    geometry: M22AirframeGeometry { partGroup: "grid" }
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        vertexColorsEnabled: true
                        lineWidth: 1.0
                    }
                }

                // Accumulated 3D voxel map (Turbo height-colored)
                Model {
                    visible: stream.showMap && stream.mapPointCount > 0
                    geometry: stream.mapGeometry
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        vertexColorsEnabled: true
                        pointSize: (root._fullScreen ? 3.2 : 2.5) * root._dprScale
                    }
                }

                // Real-time live scan overlay (bright cyan + proximity amber/red alerts)
                Model {
                    visible: stream.showScan && stream.scanPointCount > 0
                    geometry: stream.scanGeometry
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        vertexColorsEnabled: true
                        pointSize: (root._fullScreen ? 4.8 : 3.8) * root._dprScale
                    }
                }

                // Flight trajectory polyline (green -> red)
                Model {
                    visible: stream.trajPointCount > 1
                    geometry: stream.trajGeometry
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        vertexColorsEnabled: true
                        lineWidth: 2.2
                    }
                }

                // Exact M22 + Contact Probe 3D airframe model (with live articulated tilt arms!)
                Node {
                    id: m22Node
                    position: stream.hasPose ? stream.vehiclePos : Qt.vector3d(0, 0, 0)
                    rotation: stream.hasPose ? stream.vehicleQuat : Qt.quaternion(1, 0, 0, 0)

                    Model {
                        geometry: M22AirframeGeometry {
                            id: bodyGeom
                            partGroup: "body"
                        }
                        materials: PrincipledMaterial {
                            vertexColorsEnabled: true
                            roughness: 0.48
                            metalness: 0.12
                            cullMode: Material.NoCulling
                        }
                    }

                    Model {
                        geometry: M22AirframeGeometry { partGroup: "probe" }
                        materials: PrincipledMaterial {
                            vertexColorsEnabled: true
                            roughness: 0.40
                            metalness: 0.25
                            cullMode: Material.NoCulling
                        }
                    }

                    Node {
                        position: bodyGeom.armLPivot
                        eulerRotation: Qt.vector3d(-root._armTiltDeg, 0, 0)
                        Model {
                            geometry: M22AirframeGeometry { partGroup: "arm_l" }
                            materials: PrincipledMaterial {
                                vertexColorsEnabled: true
                                roughness: 0.45
                                metalness: 0.18
                                cullMode: Material.NoCulling
                            }
                        }
                    }

                    Node {
                        position: bodyGeom.armRPivot
                        eulerRotation: Qt.vector3d(-root._armTiltDeg, 0, 0)
                        Model {
                            geometry: M22AirframeGeometry { partGroup: "arm_r" }
                            materials: PrincipledMaterial {
                                vertexColorsEnabled: true
                                roughness: 0.45
                                metalness: 0.18
                                cullMode: Material.NoCulling
                            }
                        }
                    }

                    // Body FLU axes (X red fwd, Y green left, Z blue up)
                    Model {
                        geometry: M22AirframeGeometry { partGroup: "axes" }
                        materials: PrincipledMaterial {
                            lighting: PrincipledMaterial.NoLighting
                            vertexColorsEnabled: true
                            lineWidth: 2.0
                        }
                    }
                }
            }
        }

        // ---------------------------------------------------------------------
        // Touch & Mouse orbit + native PinchHandler zoom (isolated from FlyViewMap)
        // ---------------------------------------------------------------------
        Item {
            id: gestureZone
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.top: topBar.bottom
            anchors.bottom: bottomBar.top

            property real _lastX: 0
            property real _lastY: 0
            property bool _orbiting: false

            MultiPointTouchArea {
                anchors.fill: parent
                minimumTouchPoints: 1
                maximumTouchPoints: 1
                mouseEnabled: true

                touchPoints: [
                    TouchPoint { id: tp1 }
                ]

                onPressed: (points) => {
                    root._orbitTouchActive = true
                    if (tp1.pressed && !lidarPinchHandler.active) {
                        gestureZone._orbiting = true
                        gestureZone._lastX = tp1.x
                        gestureZone._lastY = tp1.y
                    }
                }

                onUpdated: (points) => {
                    if (lidarPinchHandler.active) {
                        gestureZone._orbiting = false
                        return
                    }
                    if (tp1.pressed) {
                        if (!gestureZone._orbiting) {
                            gestureZone._orbiting = true
                            gestureZone._lastX = tp1.x
                            gestureZone._lastY = tp1.y
                        } else {
                            const dx = tp1.x - gestureZone._lastX
                            const dy = tp1.y - gestureZone._lastY
                            gestureZone._lastX = tp1.x
                            gestureZone._lastY = tp1.y
                            const sens = root._fullScreen ? 0.34 : 0.52
                            root._camYawDeg = (root._camYawDeg - dx * sens) % 360
                            root._camPitchDeg = Math.max(-80, Math.min(86, root._camPitchDeg + dy * sens))
                        }
                    }
                }

                onReleased: (points) => {
                    if (!tp1.pressed) {
                        gestureZone._orbiting = false
                        root._orbitTouchActive = false
                    }
                }

                onCanceled: (points) => {
                    gestureZone._orbiting = false
                    root._orbitTouchActive = false
                }
            }

            // Native QtQuick PinchHandler takes over cleanly from 1-finger MultiPointTouchArea
            // and forbids FlightMap's underlying PinchHandler from stealing the 2-finger grab.
            PinchHandler {
                id: lidarPinchHandler
                target: null
                grabPermissions: PointerHandler.CanTakeOverFromItems | PointerHandler.TakeOverForbidden

                onActiveChanged: {
                    root._pinchActive = active
                    if (active) {
                        gestureZone._orbiting = false
                    }
                }

                onScaleChanged: (delta) => {
                    if (delta > 0.01 && isFinite(delta)) {
                        root._camDist = Math.max(0.65, Math.min(35.0, root._camDist / delta))
                    }
                }
            }

            WheelHandler {
                acceptedDevices: PointerDevice.Mouse | PointerDevice.TouchPad
                onWheel: (event) => {
                    const factor = Math.exp(-event.angleDelta.y * 0.0012)
                    root._camDist = Math.max(0.65, Math.min(35.0, root._camDist * factor))
                    event.accepted = true
                }
            }
        }

        // ---------------------------------------------------------------------
        // Top semi-transparent HUD & drag bar
        // ---------------------------------------------------------------------
        Rectangle {
            id: topBar
            anchors.top: parent.top
            anchors.left: parent.left
            anchors.right: parent.right
            height: Math.max(26, ScreenTools.defaultFontPixelHeight * 1.65)
            color: Qt.rgba(0.055, 0.082, 0.125, 0.76)

            // Drag header in PiP mode to reposition box freely on screen
            MouseArea {
                anchors.fill: parent
                enabled: !root._fullScreen
                property real startMouseX: 0
                property real startMouseY: 0
                property real startPanelX: 0
                property real startPanelY: 0
                onPressed: (mouse) => {
                    const pt = mapToItem(root, mouse.x, mouse.y)
                    startMouseX = pt.x
                    startMouseY = pt.y
                    startPanelX = panel.x
                    startPanelY = panel.y
                }
                onPositionChanged: (mouse) => {
                    if (!pressed) return
                    const pt = mapToItem(root, mouse.x, mouse.y)
                    root._hasCustomPos = true
                    root._customX = startPanelX + (pt.x - startMouseX)
                    root._customY = startPanelY + (pt.y - startMouseY)
                }
            }

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 7
                anchors.rightMargin: 5
                spacing: 5

                Rectangle {
                    width: 7
                    height: 7
                    radius: 3.5
                    color: stream.online ? "#3fb950" : "#8b949e"
                }

                QGCLabel {
                    text: stream.online
                          ? (root._fmtPts(stream.mapPointCount) + " · " + Math.round(stream.rxKbps) + "k")
                          : qsTr("等待3D点云...")
                    font.pointSize: ScreenTools.smallFontPointSize * 0.88
                    font.bold: true
                    color: "#e6edf3"
                    elide: Text.ElideRight
                    Layout.fillWidth: true
                }

                // Proximity warning pill when obstacle < 1.5 m
                Rectangle {
                    visible: stream.online && stream.minRangeM < 1.5
                    radius: 4
                    color: stream.minRangeM < 0.75 ? Qt.rgba(0.85, 0.22, 0.22, 0.88) : Qt.rgba(0.88, 0.56, 0.12, 0.88)
                    implicitWidth: proxLbl.implicitWidth + 8
                    implicitHeight: topBar.height - 8
                    QGCLabel {
                        id: proxLbl
                        anchors.centerIn: parent
                        text: qsTr("近") + stream.minRangeM.toFixed(2) + "m"
                        font.pointSize: ScreenTools.smallFontPointSize * 0.82
                        font.bold: true
                        color: "#ffffff"
                    }
                }

                QGCLabel {
                    visible: root._fullScreen && stream.online && stream.connectedHost.length > 0
                    text: stream.connectedHost
                    font.pointSize: ScreenTools.smallFontPointSize * 0.82
                    color: "#8b9eb3"
                }

                // Expand / Restore button
                Rectangle {
                    radius: 4
                    color: Qt.rgba(0.18, 0.30, 0.48, 0.85)
                    border.color: Qt.rgba(0.45, 0.72, 1.0, 0.55)
                    border.width: 1
                    implicitWidth: maxLbl.implicitWidth + 10
                    implicitHeight: topBar.height - 6
                    QGCLabel {
                        id: maxLbl
                        anchors.centerIn: parent
                        text: root._fullScreen ? qsTr("小窗") : qsTr("放大")
                        font.pointSize: ScreenTools.smallFontPointSize * 0.82
                        color: "#e6edf3"
                    }
                    MouseArea {
                        anchors.fill: parent
                        cursorShape: Qt.PointingHandCursor
                        onClicked: root._fullScreen = !root._fullScreen
                    }
                }

                // Collapse button
                Rectangle {
                    radius: 4
                    color: Qt.rgba(0.24, 0.28, 0.35, 0.85)
                    implicitWidth: topBar.height - 6
                    implicitHeight: topBar.height - 6
                    QGCLabel {
                        anchors.centerIn: parent
                        text: "×"
                        font.pointSize: ScreenTools.smallFontPointSize
                        font.bold: true
                        color: "#e6edf3"
                    }
                    MouseArea {
                        anchors.fill: parent
                        cursorShape: Qt.PointingHandCursor
                        onClicked: root._setExpanded(false)
                    }
                }
            }
        }

        // ---------------------------------------------------------------------
        // Bottom compact control strip (view presets + quality + ceiling + clear)
        // ---------------------------------------------------------------------
        Rectangle {
            id: bottomBar
            anchors.bottom: parent.bottom
            anchors.left: parent.left
            anchors.right: parent.right
            height: Math.max(26, ScreenTools.defaultFontPixelHeight * 1.65)
            color: Qt.rgba(0.055, 0.082, 0.125, 0.76)

            component MiniBtn: Rectangle {
                property string label: ""
                property bool highlighted: false
                signal triggered()
                radius: 4
                color: highlighted ? Qt.rgba(0.16, 0.44, 0.78, 0.92) : Qt.rgba(0.14, 0.20, 0.29, 0.86)
                border.color: highlighted ? "#58a6ff" : Qt.rgba(0.45, 0.60, 0.78, 0.35)
                border.width: 1
                implicitWidth: btnTxt.implicitWidth + (root._fullScreen ? 14 : 8)
                implicitHeight: bottomBar.height - 6
                QGCLabel {
                    id: btnTxt
                    anchors.centerIn: parent
                    text: parent.label
                    font.pointSize: ScreenTools.smallFontPointSize * (root._fullScreen ? 0.90 : 0.78)
                    color: "#e6edf3"
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: parent.triggered()
                }
            }

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 5
                anchors.rightMargin: 5
                spacing: root._fullScreen ? 6 : 3

                MiniBtn { label: qsTr("跟随"); onTriggered: root._setPreset("follow") }
                MiniBtn { label: qsTr("俯视"); onTriggered: root._setPreset("top") }
                MiniBtn { label: qsTr("侧视"); onTriggered: root._setPreset("side") }
                MiniBtn { label: qsTr("去顶"); highlighted: stream.hideCeiling; onTriggered: root._toggleHideCeiling() }
                MiniBtn { label: stream.fineQuality ? qsTr("精细") : qsTr("省流"); highlighted: stream.fineQuality; onTriggered: root._toggleFine() }
                MiniBtn { label: qsTr("清图"); onTriggered: stream.clearMap() }

                Item { Layout.fillWidth: true }

                MiniBtn {
                    visible: root._fullScreen
                    label: qsTr("地图")
                    highlighted: stream.showMap
                    onTriggered: stream.showMap = !stream.showMap
                }
                MiniBtn {
                    visible: root._fullScreen
                    label: qsTr("扫描")
                    highlighted: stream.showScan
                    onTriggered: stream.showScan = !stream.showScan
                }
                QGCLabel {
                    visible: root._fullScreen
                    text: qsTr("单指旋转 · 双指缩放")
                    font.pointSize: ScreenTools.smallFontPointSize * 0.82
                    color: "#8b9eb3"
                }
            }
        }
    }
}
