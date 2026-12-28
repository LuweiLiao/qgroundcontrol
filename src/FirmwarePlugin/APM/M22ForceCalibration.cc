#include "M22ForceCalibration.h"

#include <cmath>

#include "LinkInterface.h"
#include "M22FactGroup.h"
#include "M22StatusTextZh.h"
#include "MAVLinkLib.h"
#include "MultiVehicleManager.h"
#include "ParameterManager.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"

namespace {
constexpr qint64 statusTimeoutMs = 1500;
const QStringList resultNames{QStringLiteral("TTLT_FRC_OFS"), QStringLiteral("TTLT_FRC_MASS"),
                              QStringLiteral("TTLT_FRC_BZ")};
}  // namespace

M22ForceCalibration::M22ForceCalibration(M22FactGroup& group) : QObject(&group), _group(group), _vehicle(group._vehicle)
{
    connect(_vehicle, &Vehicle::mavCommandResult, this, &M22ForceCalibration::_commandResult);
    connect(_vehicle, &Vehicle::armedChanged, this, &M22ForceCalibration::changed);
    connect(_vehicle, &Vehicle::textMessageReceived, this,
            [this](int id, int component, int, const QString& text, const QString&) {
                if (_supported && id == _vehicle->id() && component == _vehicle->defaultComponentId() &&
                    text.startsWith(QStringLiteral("M22 ForceCal:"))) {
                    _append(M22StatusTextZh::translate(text));
                }
            });
}

void M22ForceCalibration::setSupported(bool enabled)
{
    if (_supported == enabled) {
        return;
    }
    _supported = enabled;
    _state = _outcome = Idle;
    _stateAt = _progressAt = -1;
    _pending = None;
    _notice.clear();
    _messages.clear();
    _readbacks.clear();
    emit messagesChanged();
    emit changed();
}

bool M22ForceCalibration::_connected() const
{
    if (!_supported || !_group.recognized() || MultiVehicleManager::instance()->activeVehicle() != _vehicle ||
        _vehicle->vehicleLinkManager()->communicationLost() || !_vehicle->parameterManager()->parametersReady()) {
        return false;
    }
    const auto link = _vehicle->vehicleLinkManager()->primaryLink().lock();
    return link && link->isConnected() && !link->isLogReplay();
}

bool M22ForceCalibration::stale() const
{
    return (_waiting() || _sampling()) && (_stateAt < 0 || _group._clock.elapsed() - _stateAt >= statusTimeoutMs ||
                                           _vehicle->vehicleLinkManager()->communicationLost());
}

double M22ForceCalibration::pitch() const
{
    return _group._fresh(_group._trueAt) && !_vehicle->vehicleLinkManager()->communicationLost()
               ? _group._pitTrue.rawValue().toDouble()
               : qQNaN();
}

double M22ForceCalibration::progress() const
{
    if (_outcome == Success) {
        return 100;
    }
    if (!_sampling()) {
        return 0;
    }
    return stale() || _progressAt < 0 || _group._clock.elapsed() - _progressAt >= statusTimeoutMs ? -1 : _progress;
}

QString M22ForceCalibration::_blockReason() const
{
    if (!_connected()) {
        return tr("请连接当前飞机，等待读取参数");
    }
    if (_vehicle->armed()) {
        return tr("飞机已解锁，请先上锁");
    }
    if (stale()) {
        return tr("校准状态中断，请等待恢复或取消校准");
    }
    if (_group._forceAt < 0 || _group._clock.elapsed() - _group._forceAt >= 500) {
        return tr("力传感器离线或数据过期，请检查连接");
    }
    if (_group.lidarCalibration()->busy() && !_group.lidarCalibration()->stale()) {
        return tr("请先完成或取消双雷达外参校准");
    }
    if (_group._waitingAck || _group._tracking ||
        _vehicle->isMavCommandPending(_vehicle->defaultComponentId(), MAV_CMD_USER_1)) {
        return tr("请等待变姿指令结束");
    }
    if (pending() || _vehicle->isMavCommandPending(_vehicle->defaultComponentId(), MAV_CMD_USER_2)) {
        return tr("等待飞控确认");
    }
    return {};
}

QString M22ForceCalibration::notice() const
{
    const QString block = _blockReason();
    return block.isEmpty() ? _notice : block;
}

bool M22ForceCalibration::canStart() const
{
    return !busy() && _blockReason().isEmpty();
}

bool M22ForceCalibration::canConfirm() const
{
    return _waiting() && _blockReason().isEmpty();
}

bool M22ForceCalibration::canCancel() const
{
    // The sensor can disappear while waiting for a pose. Cancellation needs only the aircraft link.
    return (_waiting() || _sampling()) && _connected() && !pending() &&
           !_vehicle->isMavCommandPending(_vehicle->defaultComponentId(), MAV_CMD_USER_2);
}

void M22ForceCalibration::start()
{
    if (canStart()) {
        _outcome = Idle;
        _readbacks.clear();
        _messages.clear();
        emit messagesChanged();
        _send(Start);
    }
}

void M22ForceCalibration::confirm(int pose)
{
    if (pose == _state && canConfirm()) {
        _send(Confirm, pose);
    }
}

void M22ForceCalibration::cancel()
{
    if (canCancel()) {
        _send(Cancel);
    }
}

void M22ForceCalibration::_send(Action action, int pose)
{
    _pending = action;
    _sentAt = _group._clock.elapsed();
    _notice.clear();
    _vehicle->sendMavCommand(_vehicle->defaultComponentId(), MAV_CMD_USER_2, false, action, pose);
    emit changed();
}

void M22ForceCalibration::_commandResult(int id, int component, int command, int result, int failure)
{
    if (!pending() || id != _vehicle->id() || component != _vehicle->defaultComponentId() ||
        command != MAV_CMD_USER_2) {
        return;
    }
    // The FC can send FrcCalS before the ACK. Never advance a pose based on an ACK.
    if (failure != Vehicle::MavCmdResultCommandResultOnly || result != MAV_RESULT_ACCEPTED) {
        _notice = failure != Vehicle::MavCmdResultCommandResultOnly ? tr("未收到校准应答，请核对飞控状态")
                                                                    : tr("飞控拒绝了本次操作，请查看下方消息并重试");
        _append(_notice);
        _pending = None;
    } else if (_pending == Cancel) {
        // IDLE is sent only once. An accepted cancel also confirms that the FC stopped.
        _pending = None;
        _state = Idle;
        _notice = tr("已取消校准");
    }
    emit changed();
}

void M22ForceCalibration::_append(const QString& text)
{
    if (_messages.size() >= 40) {
        _messages.removeFirst();
    }
    _messages.append(text);
    emit messagesChanged();
}

void M22ForceCalibration::handleTelemetry(const QByteArray& key, float value, quint32 bootMs)
{
    const auto now = _group._clock.elapsed();
    if (!std::isfinite(value) ||
        (_stateAt >= 0 && now - _stateAt < statusTimeoutMs && static_cast<qint32>(bootMs - _lastBootMs) < 0)) {
        return;
    }
    if (key == "FrcCalP") {
        if (_sampling() && !stale() && value >= 0 && value <= 100 &&
            (_progressAt < 0 || static_cast<qint32>(bootMs - _progressBootMs) >= 0)) {
            _progressAt = now;
            _progressBootMs = bootMs;
            _progress = value;
            emit changed();
        }
        return;
    }
    if (key != "FrcCalS" || value < 0 || value > 21 || std::trunc(value) != value) {
        return;
    }
    const int code = static_cast<int>(value);
    if (code != Idle && code != Level && code != Up && code != Down && code != SampleLevel && code != SampleUp &&
        code != SampleDown && code != Success && code != Failed) {
        return;
    }
    _stateAt = now;
    _lastBootMs = bootMs;
    const auto next = static_cast<State>(code);
    if (_state == next) {
        // A repeated WAIT may be the first packet after a temporary outage.
        emit changed();
        return;
    }
    _state = next;
    _progressAt = -1;
    _notice.clear();
    if (_waiting() || _sampling()) {
        _outcome = Idle;
        _readbacks.clear();
    } else if (_state == Success || _state == Failed) {
        _outcome = _state;
        _readbacks.clear();
        if (_state == Success) {
            refreshResults();
        }
    } else if (_outcome == Idle) {
        _notice = _pending == Cancel ? tr("已取消校准") : tr("校准已停止，请查看飞控消息");
    }
    _pending = None;
    emit changed();
}

bool M22ForceCalibration::resultsReady() const
{
    return _outcome == Success && _readbacks.size() == resultNames.size();
}

void M22ForceCalibration::refreshResults()
{
    if (_outcome != Success || !_connected()) {
        return;
    }
    auto* pm = _vehicle->parameterManager();
    for (const auto& name : resultNames) {
        if (!_readbacks.contains(name) && pm->parameterExists(-1, name)) {
            pm->refreshParameter(-1, name);
        }
    }
}

void M22ForceCalibration::handleParameter(const mavlink_message_t& message)
{
    // ParameterManager has already processed PARAM_VALUE. Verify fresh replies even for unchanged values.
    if (_outcome != Success || resultsReady()) {
        return;
    }
    mavlink_param_value_t param{};
    mavlink_msg_param_value_decode(&message, &param);
    const QByteArray id(param.param_id, sizeof(param.param_id));
    const QString name = QString::fromLatin1(id.left(id.indexOf('\0')));
    if (resultNames.contains(name) && param.param_type == MAV_PARAM_TYPE_REAL32 && std::isfinite(param.param_value) &&
        static_cast<float>(_group._parameter(name)) == param.param_value) {
        _readbacks.insert(name);
        emit changed();
    }
}

void M22ForceCalibration::tick(qint64 now)
{
    if (!_supported) {
        return;
    }
    if (pending() && now - _sentAt >= 3000) {
        _pending = None;
        _notice = tr("未收到新的校准状态，请核对飞控消息");
        _append(_notice);
    }
    emit changed();
}
