import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls
import QGroundControl.FactControls

SetupPage {
    pageComponent: Component {
        ColumnLayout {
            id: page
            width: availableWidth
            spacing: ScreenTools.defaultFontPixelHeight * 0.65

            FactPanelController { id: controller }
            readonly property var aircraft: controller.vehicle
            readonly property var tilt: aircraft && aircraft.factGroupNames.includes("m22") ? aircraft.getFactGroup("m22") : null
            readonly property bool calibrating: !!tilt && ((tilt.forceCalibration.busy && !tilt.forceCalibration.stale)
                                                           || tilt.lidarCalibration.interlockActive)
            readonly property bool writable: !!aircraft && aircraft === QGroundControl.multiVehicleManager.activeVehicle
                                             && aircraft.parameterManager.parametersReady && !aircraft.armed
                                             && !aircraft.vehicleLinkManager.communicationLost
                                             && !calibrating
            readonly property var sections: [
                [qsTr("变姿控制"), [
                    ["TTLT_ENABLE", "变姿使能"], ["TTLT_PIT_MAX", "最大变姿角 (°)"],
                    ["TTLT_RATE_MAX", "最大速率 (°/s)"], ["TTLT_RTZ_RATE", "回零速率 (°/s)"],
                    ["TTLT_BIAS_ROT", "惯导偏置旋转补偿"]
                ]],
                [qsTr("关节配置"), [
                    ["TTLT_JNT_PIT_MAX", "俯仰关节限位 (°)"], ["TTLT_JNT_ROL_MAX", "横滚关节限位 (°)"],
                    ["TTLT_SVO_RP_REV", "右俯仰反向"], ["TTLT_SVO_RP_OFF", "右俯仰偏移"],
                    ["TTLT_SVO_RR_REV", "右横滚反向"], ["TTLT_SVO_RR_OFF", "右横滚偏移"],
                    ["TTLT_SVO_LP_REV", "左俯仰反向"], ["TTLT_SVO_LP_OFF", "左俯仰偏移"],
                    ["TTLT_SVO_LR_REV", "左横滚反向"], ["TTLT_SVO_LR_OFF", "左横滚偏移"]
                ]],
                [qsTr("六自由度控制"), [
                    ["TTLT_FWD_FACT", "前向控制系数"], ["TTLT_LAT_EN", "横向控制使能"],
                    ["TTLT_LAT_FACT", "横向控制系数"], ["MOT_ALC_EN", "控制分配使能"],
                    ["MOT_ALC_F3D", "三维力分配"], ["MOT_ALC_KM", "反扭矩系数"], ["MOT_ALC_WT", "分配权重"]
                ]],
                [qsTr("TiltPos 轨迹与高度"), [
                    ["TTLT_BF_HMIN", "最低高度 (m)"], ["TTLT_BF_JERK", "加加速度限制 (m/s³)"],
                    ["TTLT_BF_ZFF", "竖直加速度前馈系数"], ["TTLT_BF_ZLEAD", "前馈超前时间 (s)"],
                    ["TTLT_BF_ZP", "竖直加速度环 P"], ["TTLT_BF_ZI", "竖直加速度环 I"]
                ]],
                [qsTr("TiltPos 水平抗扰"), [
                    ["TTLT_BF_VP", "水平速度环 P"], ["TTLT_BF_VI", "水平速度环 I"],
                    ["TTLT_BF_DWO", "扰动观测器带宽"], ["TTLT_BF_DLAM", "扰动补偿系数"]
                ]],
                [qsTr("力传感器"), [
                    ["TTLT_FRC_SCL", "量程系数", -10, 10],
                    ["TTLT_FRC_OFS", "无载零偏 (N)"],
                    ["TTLT_FRC_MASS", "探头轴向等效质量 (kg)", 0, 2],
                    ["TTLT_FRC_BZ", "横向弯矩串扰系数 (+Z，kg)", -1, 1, 0],
                    ["TTLT_FRC_FILT", "加速度滤波截止频率 (Hz)", 0, 30]
                ]],
                [qsTr("TiltContact 接触控制"), [
                    ["TCNT_MASS", "整机质量 (kg)"], ["TCNT_F_MIN", "最小目标力 (N)"],
                    ["TCNT_F_MAX", "最大目标力 (N)"], ["TCNT_F_TOUCH", "接触阈值 (N)"],
                    ["TCNT_F_LOSS", "失接触阈值 (N)"], ["TCNT_F_OVER", "过载阈值 (N)"],
                    ["TCNT_F_SLEW", "目标力变化率上限 (N/s)"], ["TCNT_F_FILT", "接触力滤波截止频率 (Hz)"],
                    ["TCNT_FF_GAIN", "轴向力前馈系数"], ["TCNT_ADM_M", "导纳虚拟质量 (kg)"],
                    ["TCNT_ADM_D", "导纳虚拟阻尼 (N·s/m)"], ["TCNT_V_APP", "接近速度上限 (m/s)"],
                    ["TCNT_V_TANG", "切向速度上限 (m/s)"], ["TCNT_V_ADM_MAX", "导纳速度上限 (m/s)"],
                    ["TCNT_LEAD_MAX", "轴向目标超前距离上限 (m)"], ["TCNT_LOSS_MS", "失接触判定时间 (ms)"]
                ]],
                [qsTr("姿态控制"), attitudeRows()],
                [qsTr("定位源"), positioningRows()]
            ].filter(section => section[1].some(row => controller.parameterExists(-1, row[0])))

            function attitudeRows() {
                const rows = [["ATC_ANGLE_MAX", "倾角限制"], ["ATC_INPUT_TC", "输入时间常数"]]
                for (const pair of [["RLL", "横滚"], ["PIT", "俯仰"], ["YAW", "航向"]]) {
                    rows.push(["ATC_ANG_" + pair[0] + "_P", pair[1] + "角度环 P"])
                    for (const gain of ["P", "I", "D", "FF", "IMAX", "FLTD", "FLTE", "FLTT"]) {
                        rows.push(["ATC_RAT_" + pair[0] + "_" + gain, pair[1] + "角速度环 " + gain])
                    }
                }
                return rows
            }

            function positioningRows() {
                const rows = [
                    ["VISO_TYPE", "动捕外部定位类型 VISO (修改需重启)"],
                    ["VISO_COMPID", "动捕 MAVLink 组件号 (推荐 197，0=不限)"],
                    ["VISO_DELAY_MS", "动捕定位延迟补偿 (ms，推荐 15)"],
                    ["VISO_POS_M_NSE", "动捕位置噪声标准差 (m)"],
                    ["VISO_VEL_M_NSE", "动捕速度噪声标准差 (m/s)"],
                    ["VISO_YAW_M_NSE", "动捕航向噪声标准差 (rad)"],
                    ["VISO_POS_X", "动捕安装偏移 X (m，M22请保持0)"],
                    ["VISO_POS_Y", "动捕安装偏移 Y (m，M22请保持0)"],
                    ["VISO_POS_Z", "动捕安装偏移 Z (m，M22请保持0)"],
                    ["VISO_ORIENT", "动捕坐标系朝向 (0=默认NED)"],
                    ["VISO_QUAL_MIN", "动捕最低质量门限 (请保持0)"],
                    ["VISO_SCALE", "动捕尺度系数 (请保持1)"],
                    ["LIO2_TYPE", "双雷达外部定位类型 LIO2 (1=MAVLink，修改需重启)"],
                    ["LIO2_COMPID", "双雷达 MAVLink 组件号 (RK3588S 固定 191)"],
                    ["LIO2_DELAY_MS", "双雷达观测延迟补偿 (ms，推荐 25)"],
                    ["LIO2_POS_M_NSE", "双雷达位置观测噪声下限 (m，推荐 0.10)"],
                    ["LIO2_VEL_M_NSE", "双雷达速度观测噪声下限 (m/s，推荐 0.15)"],
                    ["LIO2_YAW_M_NSE", "双雷达航向观测噪声下限 (rad，推荐 0.15)"],
                    ["LIO2_POS_X", "双雷达参考点偏移 X (m，已在RK补偿请保持0)"],
                    ["LIO2_POS_Y", "双雷达参考点偏移 Y (m，已在RK补偿请保持0)"],
                    ["LIO2_POS_Z", "双雷达参考点偏移 Z (m，已在RK补偿请保持0)"],
                    ["LIO2_ORIENT", "双雷达坐标系朝向 (0=默认NED)"],
                    ["LIO2_QUAL_MIN", "双雷达最低观测质量 (请保持0)"],
                    ["LIO2_SCALE", "双雷达尺度系数 (请保持1)"],
                    ["EK3_SRC_OPTIONS", "EKF3 定位源选项 (双源保持 0 避免跨组融合速度)"],
                    ["GPS1_TYPE", "主 GPS 类型 (室内请设 0)"]
                ]
                for (const set of [1, 2, 3]) {
                    for (const item of [["POSXY", "水平位置"], ["VELXY", "水平速度"], ["POSZ", "高度"],
                                        ["VELZ", "竖直速度"], ["YAW", "航向"]]) {
                        rows.push(["EK3_SRC" + set + "_" + item[0], "第 " + set + " 组 · " + item[1]])
                    }
                }
                return rows
            }

            QGCComboBox {
                id: section
                Layout.fillWidth: true
                model: page.sections.map(entry => entry[0])
            }
            QGCLabel {
                Layout.fillWidth: true
                wrapMode: Text.WordWrap
                text: page.calibrating ? qsTr("请先在传感器页完成或取消当前校准。")
                      : page.writable ? qsTr("仅显示本机固件提供的参数。修改后逐项确认写入。")
                                    : qsTr("请在连接正常、飞机上锁后修改参数。")
            }
            Repeater {
                model: section.currentIndex < 0 ? [] : page.sections[section.currentIndex][1]
                delegate: RowLayout {
                    id: row
                    required property var modelData
                    readonly property var param: controller.getParameterFact(-1, modelData[0], false)
                    readonly property bool enumerated: !!param && param.enumValues.length > 0
                    property bool edited: false
                    Layout.fillWidth: true
                    visible: !!param
                    spacing: ScreenTools.defaultFontPixelWidth
                    ColumnLayout {
                        Layout.fillWidth: true
                        Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 32
                        spacing: 0
                        QGCLabel { text: row.modelData[1] }
                        QGCLabel {
                            visible: row.modelData.length >= 4
                            font.pointSize: ScreenTools.smallFontPointSize
                            text: visible ? qsTr("范围 %1 至 %2").arg(row.modelData[2]).arg(row.modelData[3])
                                            + (row.modelData.length > 4 ? qsTr("，默认 %1").arg(row.modelData[4]) : "") : ""
                        }
                        QGCLabel {
                            font.pointSize: ScreenTools.smallFontPointSize
                            text: row.modelData[0] + "   " + (row.param ? row.param.enumOrValueString : "")
                        }
                    }
                    QGCTextField {
                        id: number
                        visible: !row.enumerated
                        enabled: page.writable
                        Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 12
                        text: row.param ? row.param.valueString : ""
                        numericValuesOnly: true
                        onTextEdited: row.edited = true
                    }
                    QGCComboBox {
                        id: choice
                        visible: row.enumerated
                        enabled: page.writable
                        Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 19
                        model: row.param ? row.param.enumStrings : []
                        currentIndex: row.enumerated ? row.param.enumIndex : -1
                        onActivated: row.edited = true
                    }
                    QGCButton {
                        text: qsTr("写入")
                        enabled: page.writable && row.edited && !!row.param
                        onClicked: {
                            if (!page.writable || !row.param) return
                            if (row.enumerated) {
                                if (choice.currentIndex < 0) return
                                row.param.enumIndex = choice.currentIndex
                            } else {
                                const error = row.param.validate(number.text, false)
                                if (error || !number.text.trim() || !isFinite(Number(number.text))) {
                                    number.showValidationError(error || qsTr("数值无效"), row.param.valueString)
                                    return
                                }
                                if (row.modelData.length >= 4 &&
                                        (Number(number.text) < row.modelData[2] || Number(number.text) > row.modelData[3])) {
                                    number.showValidationError(qsTr("请输入 %1 至 %2 之间的数值").arg(row.modelData[2]).arg(row.modelData[3]), row.param.valueString)
                                    return
                                }
                                number.clearValidationError()
                                row.param.value = number.text
                            }
                            row.edited = false
                        }
                    }
                }
            }
        }
    }
}
