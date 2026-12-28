#include "M22NavStatus.h"

#include <cmath>

#include "M22FactGroup.h"
#include "M22StatusTextZh.h"
#include "ParameterManager.h"
#include "StatusTextHandler.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"

namespace {
constexpr qint64 kOnlineTimeoutMs = 3000;
constexpr qint64 kDelayedThresholdMs = 1500;
constexpr qint64 kEkfSrcTimeoutMs = 3000;
}  // namespace

M22NavStatus::M22NavStatus(M22FactGroup& group) : QObject(&group), _group(group), _vehicle(group._vehicle)
{
    connect(_vehicle, &Vehicle::textMessageReceived, this,
            [this](int id, int component, int, const QString& text, const QString&) {
                if (id != _vehicle->id()) {
                    return;
                }
                const bool isCompanionEvent =
                    (component == companionCompId) &&
                    (text.startsWith(QStringLiteral("M22 RK:")) ||
                     text.startsWith(QStringLiteral("M22 LIO:")) ||
                     text.startsWith(QStringLiteral("M22 LidarCal:")) ||
                     text.startsWith(QStringLiteral("M22 Map:")));
                const bool isFcuEvent =
                    (component == MAV_COMP_ID_AUTOPILOT1) &&
                    (text.startsWith(QStringLiteral("M22 EKF:")) ||
                     text.startsWith(QStringLiteral("M22:")) ||
                     text.startsWith(QStringLiteral("M22 Contact:")) ||
                     text.startsWith(QStringLiteral("M22 CG:")) ||
                     text.startsWith(QStringLiteral("M22 ForceCal:")) ||
                     text.startsWith(QStringLiteral("EKF Failsafe")) ||
                     text.startsWith(QStringLiteral("EKF variance:")) ||
                     text.startsWith(QStringLiteral("Tilt servo ")) ||
                     text.startsWith(QStringLiteral("Force sensor:")) ||
                     text.startsWith(QStringLiteral("VESC:")) ||
                     text.startsWith(QStringLiteral("Using EKF Source Set")));
                if (isCompanionEvent || isFcuEvent) {
                    _appendEvent(M22StatusTextZh::translate(text));
                }
            });
}

void M22NavStatus::setSupported(bool enabled)
{
    if (_supported == enabled) {
        return;
    }
    _supported = enabled;
    if (!_supported) {
        _summaryEmitted = false;
        _events.clear();
        emit eventsChanged();
    } else {
        // Companion packets may have arrived while parameters were downloading — emit summary now!
        _maybeEmitLateJoinSummary();
    }
    emit changed();
}

bool M22NavStatus::linkLost() const
{
    return _vehicle->vehicleLinkManager()->communicationLost();
}

bool M22NavStatus::_fresh(qint64 at, qint64 maxAgeMs) const
{
    return !linkLost() && at >= 0 && (_group._clock.elapsed() - at) < maxAgeMs;
}

double M22NavStatus::_metric(double val, qint64 at, qint64 maxAgeMs) const
{
    return (_fresh(at, maxAgeMs) && std::isfinite(val)) ? val : qQNaN();
}

bool M22NavStatus::statusFresh() const
{
    return _fresh(_sysStAt, kOnlineTimeoutMs);
}

bool M22NavStatus::statusDelayed() const
{
    if (linkLost() || _sysStAt < 0) {
        return false;
    }
    const qint64 age = _group._clock.elapsed() - _sysStAt;
    return age >= kDelayedThresholdMs && age < kOnlineTimeoutMs;
}

bool M22NavStatus::rkOnline() const
{
    return _fresh(_hbAt, kOnlineTimeoutMs) || statusFresh();
}

bool M22NavStatus::ekfSrcFresh() const
{
    return _fresh(_ekfSrcAt, kEkfSrcTimeoutMs);
}

QString M22NavStatus::modeText() const
{
    if (linkLost()) {
        return tr("飞控断开");
    }
    if (!rkOnline()) {
        return tr("RK 离线");
    }
    if (!statusFresh()) {
        return tr("状态中断");
    }
    switch (mode()) {
        case ModeBoot: return tr("启动中");
        case ModeWait: return tr("等待传感器");
        case ModeInit: return tr("初始化中");
        case ModeLio:  return degraded() ? tr("LIO2 降级") : tr("LIO2 正常");
        case ModeCal:  return tr("双雷达校准");
        case ModeSwitch: return tr("模式切换");
        case ModeFault: return tr("定位故障");
        case ModeMaint: return tr("维护模式");
        default: return tr("未知");
    }
}

QString M22NavStatus::shortModeLabel() const
{
    if (linkLost() || !rkOnline()) {
        return tr("离线");
    }
    if (!statusFresh()) {
        return tr("等待");
    }
    switch (mode()) {
        case ModeBoot: return tr("启动");
        case ModeWait: return tr("等待");
        case ModeInit: return tr("初始");
        case ModeLio:
            if (ekfSrcFresh() && ekfActiveSet() == 3) return tr("气压");
            if (ekfSrcFresh() && ekfActiveSet() == 2) return tr("动捕");
            return degraded() ? tr("降级") : tr("正常");
        case ModeCal:  return tr("校准");
        case ModeSwitch: return tr("切换");
        case ModeFault: return tr("故障");
        case ModeMaint: return tr("维护");
        default: return QStringLiteral("?");
    }
}

int M22NavStatus::severityLevel() const
{
    if (linkLost() || !rkOnline()) {
        return SevOffline;
    }
    if (!statusFresh()) {
        return SevDegraded;
    }
    const int m = mode();
    if (m == ModeFault || fault()) {
        return SevFault;
    }
    if (m == ModeCal || m == ModeSwitch) {
        return SevCal;
    }
    if (m == ModeBoot || m == ModeWait || m == ModeInit) {
        return SevInit;
    }
    if (m == ModeLio) {
        const bool ekfNotPrimary = ekfSrcFresh() && (ekfActiveSet() != 1 || !ekfPosXyFused());
        if (degraded() || !leftOnline() || !rightOnline() || !ptpLocked() || !originConfirmed() ||
            ekfHeightFallback() || ekfNotPrimary) {
            return SevDegraded;
        }
        return SevOk;
    }
    return SevInit;
}

QString M22NavStatus::lioFaultText() const
{
    switch (lioFaultCode()) {
        case 0:  return tr("无");
        case 1:  return tr("飞控心跳丢失");
        case 2:  return tr("左雷达掉线");
        case 3:  return tr("右雷达掉线");
        case 4:  return tr("双雷达无数据");
        case 5:  return tr("PTP 未锁相");
        case 6:  return tr("左 IMU 丢失");
        case 7:  return tr("有效激光特征不足");
        case 8:  return tr("EKF 原点不一致");
        case 9:  return tr("解锁期重启（已禁发）");
        case 10: return tr("机载定位进程异常");
        case 11: return tr("新外参初始化失败已回退");
        case 12: return tr("PTP 时间跳变异常");
        case 13: return tr("定位跳变锁死（已停发）");
        default: return tr("未知故障 (%1)").arg(lioFaultCode());
    }
}

namespace {
QString decodeAxisSrc(uint32_t code, bool isZ, bool isYaw)
{
    switch (code & 0x3U) {
        case 1: return QObject::tr("动捕 (VISO)");
        case 2: return QObject::tr("LIO2");
        case 3: return isYaw ? QObject::tr("GSF/其他") : QObject::tr("GPS/其他");
        default:
            if (isZ) return QObject::tr("气压计");
            if (isYaw) return QObject::tr("磁罗盘/无");
            return QObject::tr("无");
    }
}
}  // namespace

QString M22NavStatus::ekfPosXyText() const
{
    return ekfSrcFresh() ? decodeAxisSrc(_ekfMask >> 2, false, false) : tr("未知");
}

QString M22NavStatus::ekfVelXyText() const
{
    return ekfSrcFresh() ? decodeAxisSrc(_ekfMask >> 4, false, false) : tr("未知");
}

QString M22NavStatus::ekfPosZText() const
{
    return ekfSrcFresh() ? decodeAxisSrc(_ekfMask >> 6, true, false) : tr("未知");
}

QString M22NavStatus::ekfVelZText() const
{
    return ekfSrcFresh() ? decodeAxisSrc(_ekfMask >> 8, false, false) : tr("未知");
}

QString M22NavStatus::ekfYawText() const
{
    if (!ekfSrcFresh()) {
        return tr("未知");
    }
    const uint32_t code = (_ekfMask >> 10) & 0x3U;
    if (code != 0U) {
        return decodeAxisSrc(code, false, true);
    }
    auto* pm = _vehicle->parameterManager();
    if (pm->parametersReady()) {
        const bool compassDisabled =
            (pm->parameterExists(-1, QStringLiteral("COMPASS_ENABLE")) &&
             pm->getParameter(-1, QStringLiteral("COMPASS_ENABLE"))->rawValue().toInt() == 0) ||
            (pm->parameterExists(-1, QStringLiteral("COMPASS_USE")) &&
             pm->getParameter(-1, QStringLiteral("COMPASS_USE"))->rawValue().toInt() == 0);
        const int setNum = ekfActiveSet();
        const auto yawKey = QStringLiteral("EK3_SRC%1_YAW").arg(setNum);
        const bool srcYawNone = (setNum >= 1 && setNum <= 3) &&
                                pm->parameterExists(-1, yawKey) &&
                                pm->getParameter(-1, yawKey)->rawValue().toInt() == 0;
        if (compassDisabled || srcYawNone) {
            return tr("纯陀螺 (无罗盘)");
        }
        return tr("磁罗盘");
    }
    return tr("纯陀螺/罗盘");
}

QString M22NavStatus::_configSummaryForSet(int setNum) const
{
    auto* pm = _vehicle->parameterManager();
    if (!pm->parametersReady()) {
        return tr("读取中");
    }
    const auto xyKey = QStringLiteral("EK3_SRC%1_POSXY").arg(setNum);
    if (!pm->parameterExists(-1, xyKey)) {
        return tr("—");
    }
    const int xy = pm->getParameter(-1, xyKey)->rawValue().toInt();
    switch (xy) {
        case 3: return tr("GPS");
        case 6: return tr("动捕 (6)");
        case 9: return tr("LIO2 (9)");
        case 0: {
            const auto zKey = QStringLiteral("EK3_SRC%1_POSZ").arg(setNum);
            const auto yKey = QStringLiteral("EK3_SRC%1_YAW").arg(setNum);
            const int z = pm->parameterExists(-1, zKey) ? pm->getParameter(-1, zKey)->rawValue().toInt() : 0;
            const int y = pm->parameterExists(-1, yKey) ? pm->getParameter(-1, yKey)->rawValue().toInt() : 0;
            if (z == 1) {
                return (y == 0) ? tr("气压+纯陀螺") : tr("气压计");
            }
            return tr("未启用");
        }
        default: return QString::number(xy);
    }
}

QString M22NavStatus::src1ConfigText() const
{
    return _configSummaryForSet(1);
}

QString M22NavStatus::src2ConfigText() const
{
    return _configSummaryForSet(2);
}

QString M22NavStatus::src3ConfigText() const
{
    return _configSummaryForSet(3);
}

void M22NavStatus::handleCompanionHeartbeat(qint64 now)
{
    _hbAt = now;
    emit changed();
}

void M22NavStatus::handleCompanionTelemetry(const QByteArray& key, float value, quint32 bootMs, qint64 now)
{
    if (!std::isfinite(value)) {
        return;
    }

    if (key == "RKSysSt") {
        if (value < 0.0f || value >= 16777216.0f || std::trunc(value) != value) {
            return;
        }
        if (_sysStAt >= 0 && (now - _sysStAt) < kOnlineTimeoutMs &&
            static_cast<qint32>(bootMs - _sysStBootMs) < 0) {
            return;
        }
        _sysStAt = now;
        _sysStBootMs = bootMs;
        _sysSt = static_cast<quint32>(std::llround(value));
        _maybeEmitLateJoinSummary();
        emit changed();
        return;
    }

    if (key == "RKTemp") { _rkTemp = value; _rkTempAt = now; }
    else if (key == "RKCpu") { _rkCpu = value; _rkCpuAt = now; }
    else if (key == "RKDisk") { _rkDisk = value; _rkDiskAt = now; }
    else if (key == "CalVer") { _calVer = static_cast<int>(std::llround(value)); _calVerAt = now; }
    else if (key == "LdrLPps") { _leftPps = value; _leftPpsAt = now; }
    else if (key == "LdrRPps") { _rightPps = value; _rightPpsAt = now; }
    else if (key == "LdrSyncU") { _syncUs = value; _syncAt = now; }
    else if (key == "LdrDrop") { _drop5s = static_cast<int>(std::llround(value)); _dropAt = now; }
    else if (key == "LioHz") { _lioHz = value; _lioHzAt = now; }
    else if (key == "LioTxHz") { _lioTxHz = value; _lioTxHzAt = now; }
    else if (key == "LioFeat") { _lioFeat = static_cast<int>(std::llround(value)); _lioFeatAt = now; }
    else if (key == "LioRes") { _lioResMm = value; _lioResAt = now; }
    else if (key == "LioAge") { _lioAgeMs = static_cast<int>(std::llround(value)); _lioAgeAt = now; }
    else if (key == "LioDelay") { _lioDelayMs = value; _lioDelayAt = now; }
    else if (key == "LioRst") { _lioRst = static_cast<int>(std::llround(value)); _lioRstAt = now; }
    else if (key == "LioFault") { _lioFault = static_cast<int>(std::llround(value)); _lioFaultAt = now; }
    else { return; }

    emit changed();
}

void M22NavStatus::handleFcuEkfSrc(float value, quint32 bootMs, qint64 now)
{
    if (!std::isfinite(value) || value < 0.0f || value >= 16777216.0f || std::trunc(value) != value) {
        return;
    }
    if (_ekfSrcAt >= 0 && (now - _ekfSrcAt) < kEkfSrcTimeoutMs &&
        static_cast<qint32>(bootMs - _ekfSrcBootMs) < 0) {
        return;
    }
    _ekfSrcAt = now;
    _ekfSrcBootMs = bootMs;
    _ekfMask = static_cast<quint32>(std::llround(value));
    emit changed();
}

void M22NavStatus::tick(qint64 now)
{
    Q_UNUSED(now);
    if (linkLost()) {
        _summaryEmitted = false;
    } else if (_supported && !_summaryEmitted && statusFresh()) {
        _maybeEmitLateJoinSummary();
    }
    emit changed();
}

void M22NavStatus::requestRefresh(bool detail)
{
    if (!_supported || linkLost() || _vehicle->isMavCommandPending(companionCompId, MAV_CMD_USER_3)) {
        return;
    }
    _vehicle->sendMavCommand(companionCompId, MAV_CMD_USER_3, false, 4.0f, detail ? 1.0f : 0.0f);
}

void M22NavStatus::_appendEvent(const QString& text)
{
    if (_events.size() >= 40) {
        _events.removeFirst();
    }
    _events.append(text);
    emit eventsChanged();
}

void M22NavStatus::_maybeEmitLateJoinSummary()
{
    if (!_supported || _summaryEmitted || !statusFresh()) {
        return;
    }
    auto* handler = _vehicle->findChild<StatusTextHandler*>();
    if (!handler) {
        return;
    }
    _summaryEmitted = true;
    const QString lr = (leftOnline() && rightOnline()) ? tr("双雷达在线")
                       : (leftOnline() ? tr("仅左雷达") : (rightOnline() ? tr("仅右雷达") : tr("雷达离线")));
    const QString ptp = ptpLocked() ? tr("PTP已锁") : tr("PTP未锁");
    const QString cal = calVersion() > 0 ? tr("外参 V%1").arg(calVersion())
                                         : (calFileValid() ? tr("已标定") : tr("未标定"));
    const QString summary = QStringLiteral("M22 机载：%1 | %2 | %3 | %4").arg(modeText(), lr, ptp, cal);
    const MAV_SEVERITY sev = (severityLevel() == SevFault) ? MAV_SEVERITY_ERROR
                             : (severityLevel() == SevDegraded ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO);
    handler->handleHTMLEscapedTextMessage(static_cast<MAV_COMPONENT>(companionCompId), sev, summary, {});
}
