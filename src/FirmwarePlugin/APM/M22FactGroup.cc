#include "M22FactGroup.h"

#include <cmath>

#include "AudioOutput.h"
#include "MAVLinkLib.h"
#include "MultiVehicleManager.h"
#include "ParameterManager.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"

namespace {
constexpr qint64 staleMs = 2000;
constexpr qint64 forceStaleMs = 1000;  // Five missed samples at 5 Hz.
constexpr qint64 reportMs = 3000;
constexpr double reportThreshold = 0.5;

void labelOption(Fact* fact, int value, const QString& label)
{
    if (!fact || !fact->metaData()) {
        return;
    }
    auto values = fact->enumValues();
    auto labels = fact->enumStrings();
    if (values.isEmpty() || labels.size() != values.size()) {
        return;  // Keep numeric editing available when metadata was not loaded.
    }
    const auto index = values.indexOf(QVariant(value));
    if (index < 0) {
        values.append(value);
        labels.append(label);
    } else if (labels[index] != label) {
        labels[index] = label;
    } else {
        return;
    }
    // Parameter metadata can be shared between aircraft.
    if (fact->metaData()->parent() != fact) {
        fact->setMetaData(new FactMetaData(*fact->metaData(), fact));
    }
    fact->setEnumInfo(labels, values);
}
}  // namespace

M22FactGroup::M22FactGroup(Vehicle* vehicle) : FactGroup(0, vehicle), _vehicle(vehicle)
{
    for (auto* fact : {&_pitOff, &_pitTrue, &_rtzCh, &_forceN, &_frcRaw, &_cntFdes}) {
        _addFact(fact);
        fact->setRawValue(qQNaN());
    }
    for (auto* fact : {&_forceN, &_frcRaw, &_cntFdes}) {
        fact->metaData()->setRawUnits(QStringLiteral("N"));
        fact->metaData()->setDecimalPlaces(2);
    }
    _clock.start();
    _timer.setInterval(200);
    connect(&_timer, &QTimer::timeout, this, &M22FactGroup::_tick);
}

void M22FactGroup::initialize()
{
    auto* pm = _vehicle->parameterManager();
    connect(pm, &ParameterManager::parametersReadyChanged, this, &M22FactGroup::_parametersReady);
    connect(_vehicle, &Vehicle::flightModeChanged, this, [this]() {
        _expireForces(_clock.elapsed());
        emit stateChanged();
    });
    connect(_vehicle, &Vehicle::rcChannelsRawChanged, this, [this](const QVector<int>& channels) {
        _channels = channels;
        _rcAt = _clock.elapsed();
    });
    connect(_vehicle, &Vehicle::mavCommandResult, this,
            [this](int id, int component, int cmd, int result, int failure) {
                if (!_waitingAck || id != _vehicle->id() || component != _vehicle->defaultComponentId() ||
                    cmd != MAV_CMD_USER_1) {
                    return;
                }
                if (failure != Vehicle::MavCmdResultCommandResultOnly) {
                    _finish(tr("未收到确认，请核对实际姿态"));
                } else if (result != MAV_RESULT_ACCEPTED) {
                    _finish(tr("飞控拒绝指令 (%1)").arg(result));
                } else {
                    _waitingAck = false;
                    _tracking = true;
                    _progress = tr("飞控已接收，等待角度反馈");
                    emit stateChanged();
                }
            });
    _parametersReady(pm->parametersReady());
}

double M22FactGroup::_parameter(const QString& key) const
{
    auto* pm = _vehicle->parameterManager();
    const auto* fact = pm->parameterExists(-1, key) ? pm->getParameter(-1, key) : nullptr;
    return fact ? fact->rawValue().toDouble() : qQNaN();
}

bool M22FactGroup::matchesFrame() const
{
    return _vehicle->parameterManager()->parametersReady() && _parameter(QStringLiteral("FRAME_CLASS")) == 7 &&
           _parameter(QStringLiteral("FRAME_TYPE")) == 24 && std::isfinite(_parameter(QStringLiteral("TTLT_ENABLE")));
}

void M22FactGroup::_parametersReady(bool ready)
{
    const bool m22 = ready && matchesFrame();
    _calibration.setSupported(m22 && _vehicle->parameterManager()->parameterExists(-1, QStringLiteral("TTLT_FRC_BZ")));
    _lidarCalibration.setSupported(m22);
    _navStatus.setSupported(m22);
    if (m22 != _recognized) {
        _recognized = m22;
        emit recognizedChanged();
    }
    if (!m22) {
        _timer.stop();
        _offAt = _trueAt = _rtzAt = _rcAt = -1;
        _expireForces(_clock.elapsed());
        _pitchChannel = _returnChannel = 0;
        _tilting = false;
        _setTelemetryAvailable(false);
        _finish({});
        return;
    }
    auto* pm = _vehicle->parameterManager();
    for (int i = 1; i <= 6; ++i) {
        const auto key = QStringLiteral("FLTMODE%1").arg(i);
        if (pm->parameterExists(-1, key)) {
            auto* fact = pm->getParameter(-1, key);
            labelOption(fact, tiltPosMode, QStringLiteral("TiltPos"));
            labelOption(fact, tiltContactMode, QStringLiteral("TiltContact"));
        }
    }
    for (int i = 1; i <= 18; ++i) {
        const auto key = QStringLiteral("RC%1_OPTION").arg(i);
        if (pm->parameterExists(-1, key)) {
            auto* fact = pm->getParameter(-1, key);
            labelOption(fact, 221, tr("M22 变姿控制"));
            labelOption(fact, 222, tr("M22 回零"));
            labelOption(fact, 223, tr("M22 六自由度平移"));
            labelOption(fact, 250, tr("M22 重心在线估计"));
        }
    }
    if (pm->parameterExists(-1, QStringLiteral("LIO2_TYPE"))) {
        for (int set = 1; set <= 3; ++set) {
            for (const char* axis : {"POSXY", "VELXY", "POSZ", "VELZ", "YAW"}) {
                const auto key = QStringLiteral("EK3_SRC%1_%2").arg(set).arg(QLatin1String(axis));
                if (pm->parameterExists(-1, key)) {
                    auto* fact = pm->getParameter(-1, key);
                    labelOption(fact, 6, tr("ExternalNav (动捕)"));
                    labelOption(fact, 9, tr("LIO2 (双雷达定位)"));
                }
            }
        }
    }
    _timer.start();
}

void M22FactGroup::handleMessage(Vehicle* vehicle, const mavlink_message_t& message)
{
    if (!vehicle || vehicle != _vehicle || message.sysid != vehicle->id()) {
        return;
    }
    if (message.compid == M22LidarCalibration::companionCompId) {
        const auto now = _clock.elapsed();
        if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            _navStatus.handleCompanionHeartbeat(now);
            return;
        }
        if (message.msgid == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) {
            mavlink_named_value_float_t data{};
            mavlink_msg_named_value_float_decode(&message, &data);
            const QByteArray name(data.name, sizeof(data.name));
            const auto key = name.left(name.indexOf('\0'));
            // Always cache companion nav status even while parameters are still loading!
            _navStatus.handleCompanionTelemetry(key, data.value, data.time_boot_ms, now);
            if (_lidarCalibration.supported()) {
                _lidarCalibration.handleTelemetry(key, data.value, data.time_boot_ms);
            }
        }
        return;
    }
    if (message.compid != vehicle->defaultComponentId()) {
        return;
    }
    if (message.msgid == MAVLINK_MSG_ID_PARAM_VALUE && _calibration.supported()) {
        _calibration.handleParameter(message);
    }
    if (message.msgid != MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) {
        return;
    }
    mavlink_named_value_float_t data{};
    mavlink_msg_named_value_float_decode(&message, &data);
    const QByteArray name(data.name, sizeof(data.name));
    const auto key = name.left(name.indexOf('\0'));
    if (_calibration.supported() && (key == "FrcCalS" || key == "FrcCalP")) {
        _calibration.handleTelemetry(key, data.value, data.time_boot_ms);
        return;
    }
    if (key == "M22EkfSrc") {
        _navStatus.handleFcuEkfSrc(data.value, data.time_boot_ms, _clock.elapsed());
        return;
    }
    if (_recognized && (key == "ForceN" || key == "CntFdes" || key == "FrcRaw")) {
        const bool target = key == "CntFdes";
        const bool valid = std::isfinite(data.value) && (!target || contactMode()) &&
                           !_vehicle->vehicleLinkManager()->communicationLost();
        auto& receivedAt = target ? _fdesAt : (key == "FrcRaw" ? _rawAt : _forceAt);
        auto& fact = target ? _cntFdes : (key == "FrcRaw" ? _frcRaw : _forceN);
        receivedAt = valid ? _clock.elapsed() : -1;
        fact.setRawValue(valid ? data.value : qQNaN());
        return;
    }
    if (!std::isfinite(data.value)) {
        return;
    }
    if (key == "PitOff") {
        _pitOff.setRawValue(data.value);
        _offAt = _clock.elapsed();
    } else if (key == "PitTrue") {
        _pitTrue.setRawValue(data.value);
        _trueAt = _clock.elapsed();
    } else if (key == "RTZCh" && (data.value == 0 || data.value == 1)) {
        _rtzCh.setRawValue(data.value);
        _rtzAt = _clock.elapsed();
    }
}

bool M22FactGroup::contactMode() const
{
    return _recognized && (_vehicle->baseMode() & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) &&
           _vehicle->customMode() == tiltContactMode;
}

void M22FactGroup::_expireForces(qint64 now)
{
    const bool online = _recognized && !_vehicle->vehicleLinkManager()->communicationLost();
    if (_rawAt >= 0 && (!online || now - _rawAt >= forceStaleMs)) {
        _rawAt = -1;
        _frcRaw.setRawValue(qQNaN());
    }
    if (_forceAt >= 0 && (!online || now - _forceAt >= forceStaleMs)) {
        _forceAt = -1;
        _forceN.setRawValue(qQNaN());
    }
    if (_fdesAt >= 0 && (!online || !contactMode() || now - _fdesAt >= forceStaleMs)) {
        _fdesAt = -1;
        _cntFdes.setRawValue(qQNaN());
    }
}

bool M22FactGroup::_fresh(qint64 time) const
{
    return time >= 0 && _clock.elapsed() - time < staleMs;
}

double M22FactGroup::maxAngle() const
{
    const double limit = _parameter(QStringLiteral("TTLT_PIT_MAX"));
    return std::isfinite(limit) ? qBound(0., limit, 120.) : 0.;
}

double M22FactGroup::maxRate() const
{
    const double rate = _parameter(QStringLiteral("TTLT_RATE_MAX"));
    return std::isfinite(rate) && rate >= 0.1 ? rate : 0.;
}

int M22FactGroup::_radioPwm(int channel) const
{
    if (!_recognized || channel <= 0 || !_fresh(_rcAt) || _vehicle->vehicleLinkManager()->communicationLost()) {
        return 0;
    }
    const int pwm = _channels.value(channel - 1);
    return pwm >= 900 && pwm <= 2100 ? pwm : 0;
}

QVariant M22FactGroup::stickCentered() const
{
    // An invalid QVariant is distinct from a valid stick outside the dead zone.
    const int pwm = _radioPwm(_pitchChannel);
    if (!pwm) {
        return {};
    }
    const auto prefix = QStringLiteral("RC%1_").arg(_pitchChannel);
    const double trim = _parameter(prefix + QStringLiteral("TRIM"));
    const double dz = _parameter(prefix + QStringLiteral("DZ"));
    if (!std::isfinite(trim) || !std::isfinite(dz) || trim < 900 || trim > 2100 || dz < 0) {
        return {};
    }
    return std::abs(pwm - trim) <= dz;
}

int M22FactGroup::returnSwitchPwm() const
{
    // RTZCh only confirms low vs. non-low. Reject inconsistent or stale samples.
    const int pwm = _radioPwm(_returnChannel);
    if (!pwm || !_fresh(_rtzAt) || _rtzCh.rawValue().toDouble() != (pwm < 1500 ? 0.0 : 1.0)) {
        return 0;
    }
    return pwm;
}

QString M22FactGroup::_controlBlock() const
{
    if (_calibration.busy() && !_calibration.stale()) {
        return tr("请先完成或取消力传感器校准");
    }
    if (_lidarCalibration.interlockActive()) {
        return tr("请先完成或取消双雷达外参校准");
    }
    if (!_recognized || MultiVehicleManager::instance()->activeVehicle() != _vehicle ||
        _vehicle->vehicleLinkManager()->communicationLost() || !_fresh(_offAt) || !_fresh(_trueAt) || !_fresh(_rtzAt)) {
        return tr("等待当前飞机的变姿遥测");
    }
    if (!matchesFrame() || _parameter(QStringLiteral("TTLT_ENABLE")) != 1 || maxAngle() <= 0 || maxRate() <= 0) {
        return tr("请检查变姿使能、角度和速率限制");
    }
    if (!_fresh(_rcAt) || _pitchChannel <= 0 || _returnChannel <= 0) {
        return tr("等待遥控器通道 221 和 222 的有效信号");
    }
    const int rtz = returnSwitchPwm();
    if (!rtz || rtz >= 1500) {
        return tr("回零开关未在低位");
    }
    if (!stickCentered().toBool()) {
        return tr("变姿杆未回中或未校准");
    }
    return {};
}

QString M22FactGroup::inhibit() const
{
    return (_waitingAck || _tracking) ? tr("指令处理中") : _controlBlock();
}

void M22FactGroup::requestTilt(double angle, double rate)
{
    if (!_timer.isActive() || !inhibit().isEmpty() || !std::isfinite(angle) || !std::isfinite(rate) ||
        std::abs(angle) > maxAngle() || rate < 0 || rate > maxRate() || (rate > 0 && rate < 0.1) ||
        _vehicle->isMavCommandPending(_vehicle->defaultComponentId(), MAV_CMD_USER_1)) {
        return;
    }
    _target = angle;
    _settledAt = -1;
    _waitingAck = true;
    _deadline = _clock.elapsed() + 5000 +
                qRound64(1000 * std::abs(angle - _pitOff.rawValue().toDouble()) / (rate > 0 ? rate : maxRate()));
    _progress = tr("已发送，等待飞控确认");
    emit stateChanged();
    _vehicle->sendMavCommand(_vehicle->defaultComponentId(), MAV_CMD_USER_1, false, rate > 0 ? 1.f : 0.f,
                             static_cast<float>(angle), static_cast<float>(rate));
}

void M22FactGroup::_finish(const QString& text)
{
    _waitingAck = _tracking = false;
    _progress = text;
    emit stateChanged();
}

void M22FactGroup::_tick()
{
    const auto now = _clock.elapsed();
    _expireForces(now);
    _calibration.tick(now);
    _lidarCalibration.tick(now);
    _navStatus.tick(now);
    const bool current = MultiVehicleManager::instance()->activeVehicle() == _vehicle;
    const bool valid =
        _fresh(_offAt) && _fresh(_trueAt) && _fresh(_rtzAt) && !_vehicle->vehicleLinkManager()->communicationLost();
    _setTelemetryAvailable(valid);
    _pitchChannel = _returnChannel = 0;
    for (int i = 1; i <= 18; ++i) {
        const auto option = _parameter(QStringLiteral("RC%1_OPTION").arg(i));
        if (option == 221) {
            _pitchChannel = _pitchChannel ? -1 : i;
        } else if (option == 222) {
            _returnChannel = _returnChannel ? -1 : i;
        }
    }
    const double offset = _pitOff.rawValue().toDouble();
    const double actual = _pitTrue.rawValue().toDouble();
    if (_waitingAck || _tracking) {
        if (!_controlBlock().isEmpty()) {
            _finish(tr("停止跟踪，请核对遥控器与飞机状态"));
        } else if (now >= _deadline) {
            _finish(tr("超时，未确认到达"));
        } else if (_tracking) {
            if (std::abs(offset - _target) < 0.2 && std::abs(actual - _target) < 2.) {
                if (_settledAt < 0) {
                    _settledAt = now;
                } else if (now - _settledAt >= 500) {
                    _finish(tr("已到达 %1°").arg(_target, 0, 'f', 1));
                }
            } else {
                _settledAt = -1;
                _progress = tr("跟踪目标 %1°").arg(_target, 0, 'f', 1);
            }
        }
    }
    if (current && valid && _announce) {
        const bool tilted = std::abs(offset) >= reportThreshold;
        if (tilted && (!_tilting || now - _lastReport >= reportMs)) {
            AudioOutput::instance()->say(tr("指令 %1 度，实际 %2 度").arg(qRound(offset)).arg(qRound(actual)));
            _lastReport = now;
        } else if (!tilted && _tilting) {
            AudioOutput::instance()->say(tr("变姿指令回零，实际 %1 度").arg(qRound(actual)));
        }
        _tilting = tilted;
    } else {
        _tilting = false;
    }
    emit stateChanged();
}
