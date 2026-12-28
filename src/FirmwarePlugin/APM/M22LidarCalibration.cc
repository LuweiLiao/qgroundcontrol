#include "M22LidarCalibration.h"

#include <cmath>

#include "LinkInterface.h"
#include "M22FactGroup.h"
#include "M22StatusTextZh.h"
#include "MultiVehicleManager.h"
#include "ParameterManager.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"

namespace {
constexpr qint64 staleTimeoutMs = 2500;
constexpr qint64 onlineTimeoutMs = 3000;
constexpr qint64 pendingTimeoutMs = 6000;
}  // namespace

M22LidarCalibration::M22LidarCalibration(M22FactGroup& group) : QObject(&group), _group(group), _vehicle(group._vehicle)
{
    connect(_vehicle, &Vehicle::mavCommandResult, this, &M22LidarCalibration::_commandResult);
    connect(_vehicle, &Vehicle::armedChanged, this, &M22LidarCalibration::changed);
    connect(_vehicle, &Vehicle::textMessageReceived, this,
            [this](int id, int component, int, const QString& text, const QString&) {
                if (_supported && id == _vehicle->id() && component == companionCompId &&
                    text.startsWith(QStringLiteral("M22 LidarCal:"))) {
                    _append(M22StatusTextZh::translate(text));
                }
            });
}

void M22LidarCalibration::setSupported(bool enabled)
{
    if (_supported == enabled) {
        return;
    }
    _supported = enabled;
    _state = _outcome = Idle;
    _pending = None;
    _sentAt = _telemetryAt = _stateAt = _progressAt = _readyAt = _pitchAt = _rollAt = _syncAt = -1;
    _readyMask = 0;
    _progress = 0;
    _pitch = _roll = _syncUs = qQNaN();
    _clearResults();
    _notice.clear();
    _messages.clear();
    emit messagesChanged();
    emit changed();
}

void M22LidarCalibration::_clearResults()
{
    _resultMask = 0;
    _medBefore = _medAfter = _sideBefore = _sideAfter = _rotDeg = _transMm = _gravDeg = qQNaN();
}

bool M22LidarCalibration::_connected() const
{
    if (!_supported || !_group.recognized() || MultiVehicleManager::instance()->activeVehicle() != _vehicle ||
        _vehicle->vehicleLinkManager()->communicationLost() || !_vehicle->parameterManager()->parametersReady()) {
        return false;
    }
    const auto link = _vehicle->vehicleLinkManager()->primaryLink().lock();
    return link && link->isConnected() && !link->isLogReplay();
}

bool M22LidarCalibration::online() const
{
    return _connected() && ((_telemetryAt >= 0 && _group._clock.elapsed() - _telemetryAt < onlineTimeoutMs) ||
                            _group.navStatus()->rkOnline());
}

int M22LidarCalibration::readyMask() const
{
    // P0-12: LdrReady uses its OWN freshness timer so stale LiDAR readiness can never stay green via LdrCalS!
    if (!_connected()) {
        return 0;
    }
    if (_readyAt >= 0 && _group._clock.elapsed() - _readyAt < onlineTimeoutMs) {
        return _readyMask;
    }
    return 0;
}

bool M22LidarCalibration::interlockActive() const
{
    // P0-13: Keep tilt/parameter write interlocks held even if telemetry briefly drops during active calibration!
    return busy() || _group.navStatus()->fcuCalInterlock();
}

bool M22LidarCalibration::stale() const
{
    return (_switching() || _waiting() || _sampling() || _solving()) &&
           (_stateAt < 0 || _group._clock.elapsed() - _stateAt >= staleTimeoutMs ||
            _vehicle->vehicleLinkManager()->communicationLost());
}

double M22LidarCalibration::pitch() const
{
    return _connected() && _pitchAt >= 0 && _group._clock.elapsed() - _pitchAt < onlineTimeoutMs ? _pitch : qQNaN();
}

double M22LidarCalibration::roll() const
{
    return _connected() && _rollAt >= 0 && _group._clock.elapsed() - _rollAt < onlineTimeoutMs ? _roll : qQNaN();
}

double M22LidarCalibration::syncUs() const
{
    return _connected() && ptpLocked() && _syncAt >= 0 && _group._clock.elapsed() - _syncAt < onlineTimeoutMs &&
                   _syncUs >= 0
               ? _syncUs
               : qQNaN();
}

double M22LidarCalibration::progress() const
{
    if (_outcome == Success && !_waiting() && !_sampling() && !_solving()) {
        return 100;
    }
    if (!_sampling() && !_solving()) {
        return 0;
    }
    return stale() || _progressAt < 0 || _group._clock.elapsed() - _progressAt >= staleTimeoutMs ? -1 : _progress;
}

QString M22LidarCalibration::_blockReason(bool requireStill) const
{
    if (!_connected()) {
        return tr("请连接当前飞机，等待读取参数");
    }
    if (_vehicle->armed()) {
        return tr("飞机已解锁，请先上锁后再校准双雷达");
    }
    if (_group.forceCalibration()->busy() && !_group.forceCalibration()->stale()) {
        return tr("请先完成或取消力传感器校准");
    }
    if (_group._waitingAck || _group._tracking ||
        _vehicle->isMavCommandPending(_vehicle->defaultComponentId(), MAV_CMD_USER_1)) {
        return tr("请等待变姿指令结束");
    }
    if (!online()) {
        return tr("伴随计算机（RK3588S）离线，未收到校准心跳或遥测");
    }
    if (stale()) {
        return tr("校准状态中断，请等待恢复或取消校准");
    }
    if (!fcuSeen()) {
        return tr("RK3588S 未检测到飞控心跳，请检查机载网线连接");
    }
    if (!leftOnline() || !rightOnline()) {
        return tr("双 MID-360 未全部在线，请检查雷达供电与交换机");
    }
    if (!ptpLocked()) {
        return tr("双雷达 PTP 同步未锁定，请等待授时服务锁相");
    }
    if (requireStill && !still()) {
        return tr("机身未静止，请扶稳或放稳后再确认采样");
    }
    if (pending() || _vehicle->isMavCommandPending(companionCompId, MAV_CMD_USER_3)) {
        return tr("等待 RK3588S 应答");
    }
    return {};
}

QString M22LidarCalibration::notice() const
{
    const QString block = _blockReason(_waiting());
    return block.isEmpty() ? _notice : block;
}

bool M22LidarCalibration::canStart() const
{
    return !busy() && _blockReason(false).isEmpty();
}

bool M22LidarCalibration::canConfirm() const
{
    return _waiting() && _blockReason(true).isEmpty();
}

bool M22LidarCalibration::canCancel() const
{
    // Cancellation needs only the aircraft link so users can exit even if a LiDAR drops or telemetry is stale.
    return (_switching() || _waiting() || _sampling() || _solving()) && _connected() && !pending() &&
           !_vehicle->isMavCommandPending(companionCompId, MAV_CMD_USER_3);
}

void M22LidarCalibration::start()
{
    if (canStart()) {
        _messages.clear();
        emit messagesChanged();
        _send(Start);
    }
}

void M22LidarCalibration::confirm(int pose)
{
    if (pose == _state && canConfirm()) {
        _send(Confirm, pose);
    }
}

void M22LidarCalibration::cancel()
{
    if (canCancel()) {
        _send(Cancel);
    }
}

void M22LidarCalibration::refresh()
{
    if (!online() || pending() || _vehicle->isMavCommandPending(companionCompId, MAV_CMD_USER_3)) {
        return;
    }
    _vehicle->sendMavCommand(companionCompId, MAV_CMD_USER_3, false, Refresh, 0);
}

void M22LidarCalibration::_send(Action action, int pose)
{
    _pending = action;
    _sentAt = _group._clock.elapsed();
    _notice.clear();
    _vehicle->sendMavCommand(companionCompId, MAV_CMD_USER_3, false, action, pose);
    emit changed();
}

void M22LidarCalibration::_commandResult(int id, int component, int command, int result, int failure)
{
    if (!pending() || id != _vehicle->id() || component != companionCompId || command != MAV_CMD_USER_3) {
        return;
    }
    // Companion may send updated LdrCalS before the ACK. Never advance a pose based on an ACK.
    if (failure != Vehicle::MavCmdResultCommandResultOnly || result != MAV_RESULT_ACCEPTED) {
        if (_pending == Cancel && failure != Vehicle::MavCmdResultCommandResultOnly && (stale() || !online())) {
            _pending = None;
            _state = Idle;
            _progress = 0;
            _notice = tr("RK3588S 无响应，已本地退出校准");
            _append(_notice);
            emit changed();
            return;
        }
        _notice = failure != Vehicle::MavCmdResultCommandResultOnly ? tr("未收到 RK3588S 应答，请核对链路与校准服务")
                                                                    : tr("RK3588S 拒绝了本次操作，请查看下方消息并重试");
        _append(_notice);
        _pending = None;
    } else if (_pending == Cancel) {
        _pending = None;
        _state = Idle;
        _progress = 0;
        _notice = tr("已取消校准");
    }
    emit changed();
}

void M22LidarCalibration::_append(const QString& text)
{
    if (_messages.size() >= 40) {
        _messages.removeFirst();
    }
    _messages.append(text);
    emit messagesChanged();
}

void M22LidarCalibration::handleTelemetry(const QByteArray& key, float value, quint32 bootMs)
{
    if (!_supported || !std::isfinite(value)) {
        return;
    }
    const auto now = _group._clock.elapsed();

    if (key == "LdrReady") {
        if (value < 0 || value > 63 || std::trunc(value) != value) {
            return;
        }
        if (_readyAt >= 0 && now - _readyAt < onlineTimeoutMs && static_cast<qint32>(bootMs - _readyBootMs) < 0) {
            return;
        }
        _readyAt = now;
        _telemetryAt = now;
        _readyBootMs = bootMs;
        _readyMask = static_cast<int>(value);
        emit changed();
        return;
    }

    if (key == "LdrPitch") {
        _pitch = value;
        _pitchAt = now;
        emit changed();
        return;
    }
    if (key == "LdrRoll") {
        _roll = value;
        _rollAt = now;
        emit changed();
        return;
    }
    if (key == "LdrSyncU") {
        _syncUs = value;
        _syncAt = now;
        emit changed();
        return;
    }

    // Calibration quality result metrics (sent on Success/Failed or Refresh).
    struct MetricSlot
    {
        const char* name;
        int bit;
        double M22LidarCalibration::*field;
    };
    static constexpr MetricSlot metricSlots[] = {
        {"LdrMedB", 1 << 0, &M22LidarCalibration::_medBefore},
        {"LdrMedA", 1 << 1, &M22LidarCalibration::_medAfter},
        {"LdrSideB", 1 << 2, &M22LidarCalibration::_sideBefore},
        {"LdrSideA", 1 << 3, &M22LidarCalibration::_sideAfter},
        {"LdrRotD", 1 << 4, &M22LidarCalibration::_rotDeg},
        {"LdrTrnM", 1 << 5, &M22LidarCalibration::_transMm},
        {"LdrGravD", 1 << 6, &M22LidarCalibration::_gravDeg},
    };
    for (const auto& slot : metricSlots) {
        if (key == slot.name) {
            if (_waiting() || _sampling()) {
                return;  // Ignore stale result bursts while waiting/sampling a new calibration.
            }
            this->*(slot.field) = value;
            _resultMask |= slot.bit;
            emit changed();
            return;
        }
    }

    if (key == "LdrCalP") {
        if ((_sampling() || _solving()) && !stale() && value >= 0 && value <= 100 &&
            (_progressAt < 0 || static_cast<qint32>(bootMs - _progressBootMs) >= 0)) {
            _progressAt = now;
            _progressBootMs = bootMs;
            _progress = value;
            emit changed();
        }
        return;
    }

    if (key != "LdrCalS" || value < 0 || value > 21 || std::trunc(value) != value) {
        return;
    }
    if (_stateAt >= 0 && now - _stateAt < onlineTimeoutMs && static_cast<qint32>(bootMs - _stateBootMs) < 0) {
        return;
    }
    const int code = static_cast<int>(value);
    if (code != Idle && (code < WaitPose1 || code > Restoring) && (code < SamplePose1 || code > SamplePose4) &&
        code != Solving && code != Success && code != Failed) {
        return;
    }
    _stateAt = now;
    _telemetryAt = now;
    _stateBootMs = bootMs;
    const auto next = static_cast<State>(code);
    if (_state == next) {
        emit changed();
        return;
    }

    _state = next;
    _progressAt = -1;
    _notice.clear();
    if (_waiting() || _sampling() || _solving()) {
        _outcome = Idle;
        _clearResults();
        if (_waiting()) {
            _progress = 0;
        }
    } else if (_state == Switching) {
        _outcome = Idle;
        _clearResults();
        _progress = 0;
    } else if (_state == Restoring) {
        // Preserve Success/Failed outcome & quality metrics while LIO2 restarts and confirms active version!
    } else if (_state == Success || _state == Failed) {
        _outcome = _state;
        _progress = (_state == Success) ? 100 : 0;
    } else if (_outcome == Idle) {
        _notice = _pending == Cancel ? tr("已取消校准") : tr("校准已停止，请查看下方消息");
        _progress = 0;
    }
    _pending = None;
    emit changed();
}

void M22LidarCalibration::tick(qint64 now)
{
    if (!_supported) {
        return;
    }
    if (pending() && now - _sentAt >= pendingTimeoutMs) {
        _pending = None;
        _notice = tr("未收到新的校准状态，请核对 RK3588S 校准服务");
        _append(_notice);
    }
    emit changed();
}
