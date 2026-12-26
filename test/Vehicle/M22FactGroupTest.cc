#include "M22FactGroupTest.h"

#include <QtCore/QScopeGuard>

#include "FirmwarePlugin.h"
#include "M22FactGroup.h"
#include "MAVLinkLib.h"
#include "ParameterManager.h"
#include "Vehicle.h"

void M22FactGroupTest::_stickAndReturnSwitch()
{
    QVERIFY(_vehicle);
    auto* pm = _vehicle->parameterManager();
    for (const auto& name : {"RC14_OPTION", "RC12_OPTION", "RC14_TRIM", "RC14_DZ"}) {
        QVERIFY(pm->parameterExists(-1, QString::fromLatin1(name)));
    }
    pm->getParameter(-1, QStringLiteral("RC14_OPTION"))->containerSetRawValue(221);
    pm->getParameter(-1, QStringLiteral("RC12_OPTION"))->containerSetRawValue(222);
    pm->getParameter(-1, QStringLiteral("RC14_TRIM"))->containerSetRawValue(1505);
    pm->getParameter(-1, QStringLiteral("RC14_DZ"))->containerSetRawValue(50);

    M22FactGroup group(_vehicle);
    group._recognized = true;
    group._channels.fill(1500, 16);
    group._rcAt = group._rtzAt = group._clock.elapsed();
    group._tick();
    QCOMPARE(group.pitchChannel(), 14);
    QCOMPARE(group.returnChannel(), 12);
    group._channels[11] = 1051;
    group.rtzCh()->setRawValue(0);
    group.pitOff()->setRawValue(-110.0);
    group._channels[13] = 1455;
    QCOMPARE(group.stickCentered(), QVariant(true));
    QCOMPARE(group.returnSwitchPwm(), 1051);
    group._channels[13] = 1454;
    QCOMPARE(group.stickCentered(), QVariant(false));
    group._channels[13] = 1555;
    QCOMPARE(group.stickCentered(), QVariant(true));
    group._channels[13] = 1556;
    group.pitOff()->setRawValue(0.0);
    group._channels[11] = 1951;
    group.rtzCh()->setRawValue(1);
    QCOMPARE(group.returnSwitchPwm(), 1951);
    QCOMPARE(group.stickCentered(), QVariant(false));

    pm->getParameter(-1, QStringLiteral("RC12_OPTION"))->containerSetRawValue(221);
    group._tick();
    QVERIFY(!group.stickCentered().isValid());
    QCOMPARE(group.returnSwitchPwm(), 0);
}

void M22FactGroupTest::_unavailableInputs()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    group._recognized = true;
    group._pitchChannel = 14;
    group._returnChannel = 12;
    group._channels.fill(1500, 16);
    group._channels[11] = 1051;
    group.rtzCh()->setRawValue(0);
    group._rtzAt = group._clock.elapsed();
    QVERIFY(!group.stickCentered().isValid());
    QCOMPARE(group.returnSwitchPwm(), 0);

    group._rcAt = group._clock.elapsed();
    group._channels[13] = 0;
    QVERIFY(!group.stickCentered().isValid());
    group.rtzCh()->setRawValue(1);
    QCOMPARE(group.returnSwitchPwm(), 0);
    group._channels[11] = 1600;
    QCOMPARE(group.returnSwitchPwm(), 1600);
    group._rtzAt = -1;
    QCOMPARE(group.returnSwitchPwm(), 0);
    group._channels.resize(8);
    QVERIFY(!group.stickCentered().isValid());
    group._pitchChannel = -1;
    QVERIFY(!group.stickCentered().isValid());
}

void M22FactGroupTest::_flightModes()
{
    QVERIFY(_vehicle && _mockLink);
    Vehicle tri(_mockLink, _vehicle->id() + 1, MAV_COMP_ID_AUTOPILOT1, MAV_AUTOPILOT_ARDUPILOTMEGA, MAV_TYPE_TRICOPTER);
    const auto close = qScopeGuard([&tri]() { tri.closeVehicle(); });
    auto* group = qobject_cast<M22FactGroup*>(tri.factGroups().value(QStringLiteral("m22")));
    QVERIFY(group);
    auto* plugin = tri.firmwarePlugin();
    QVERIFY(!tri.flightModes().contains(QStringLiteral("TiltContact")));
    group->_recognized = true;
    FlightModeList reported = {{QStringLiteral("Loiter"), 5, true, true}};
    plugin->updateAvailableFlightModes(reported);
    QCOMPARE(tri.flightModes(), QStringList({"Loiter", "TiltPos", "TiltContact"}));
    reported.append(FirmwareFlightMode{QStringLiteral("TCNT"), 30, true, true});
    plugin->updateAvailableFlightModes(reported);
    QCOMPARE(tri.flightModes(), QStringList({"Loiter", "TiltPos", "TiltContact"}));
    QCOMPARE(plugin->flightMode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 29), QStringLiteral("TiltPos"));
    QCOMPARE(plugin->flightMode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 30), QStringLiteral("TiltContact"));
    uint8_t base = 0;
    uint32_t custom = 0;
    QVERIFY(plugin->setFlightMode(QStringLiteral("TiltContact"), &base, &custom));
    QCOMPARE(custom, 30U);
    QVERIFY(base & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED);
    QVERIFY(!_vehicle->flightModes().contains(QStringLiteral("TiltContact")));
    group->_parametersReady(false);
    QVERIFY(!tri.flightModes().contains(QStringLiteral("TiltContact")));
}

void M22FactGroupTest::_parameterLabels()
{
    QVERIFY(_vehicle);
    auto* pm = _vehicle->parameterManager();
    M22FactGroup group(_vehicle);
    group._parametersReady(true);
    QVERIFY(!group.recognized());
    pm->getParameter(-1, QStringLiteral("FRAME_CLASS"))->containerSetRawValue(7);
    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(24);
    mavlink_param_value_t param{};
    qstrncpy(param.param_id, "TTLT_ENABLE", sizeof(param.param_id));
    param.param_type = MAV_PARAM_TYPE_REAL32;
    param.param_value = 1;
    param.param_index = UINT16_MAX;
    mavlink_message_t msg{};
    mavlink_msg_param_value_encode(_vehicle->id(), _vehicle->defaultComponentId(), &msg, &param);
    pm->mavlinkMessageReceived(msg);

    for (int i = 1; i <= 6; ++i) {
        auto* fact = pm->getParameter(-1, QStringLiteral("FLTMODE%1").arg(i));
        fact->setMetaData(new FactMetaData(fact->type(), fact));
        fact->setEnumInfo({"Loiter", "TCNT"}, {5, 30});
    }
    auto* rc = pm->getParameter(-1, QStringLiteral("RC7_OPTION"));
    rc->setMetaData(new FactMetaData(rc->type(), rc));
    rc->setEnumInfo({"Disabled"}, {0});
    rc->containerSetRawValue(250);
    group._parametersReady(true);
    group._parametersReady(true);
    QVERIFY(group.recognized());
    for (int i = 1; i <= 6; ++i) {
        auto* fact = pm->getParameter(-1, QStringLiteral("FLTMODE%1").arg(i));
        QCOMPARE(fact->enumValues(), QVariantList({5, 30, 29}));
        QCOMPARE(fact->enumStrings(), QStringList({"Loiter", "TiltContact", "TiltPos"}));
    }
    QCOMPARE(rc->enumValues().count(250), 1);
    QCOMPARE(rc->enumStringValue(), QStringLiteral("M22 重心在线估计"));
    QVERIFY(!pm->pendingWrites());
}

void M22FactGroupTest::_contactForces()
{
    QVERIFY(_vehicle && _mockLink);
    M22FactGroup group(_vehicle);
    group.initialize();
    group._recognized = true;
    const auto sendMode = [this](uint32_t mode) {
        mavlink_message_t msg{};
        mavlink_msg_heartbeat_pack_chan(_vehicle->id(), _vehicle->defaultComponentId(), _mockLink->mavlinkChannel(),
                                        &msg, _vehicle->vehicleType(), MAV_AUTOPILOT_ARDUPILOTMEGA,
                                        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, MAV_STATE_STANDBY);
        _mockLink->respondWithMavlinkMessage(msg);
    };
    const auto sendForce = [this, &group](const char* name, float value, int component = MAV_COMP_ID_AUTOPILOT1) {
        mavlink_named_value_float_t data{};
        qstrncpy(data.name, name, sizeof(data.name));
        data.value = value;
        mavlink_message_t msg{};
        mavlink_msg_named_value_float_encode(_vehicle->id(), component, &msg, &data);
        group.handleMessage(_vehicle, msg);
    };
    sendForce("CntFdes", 1.0f);
    QVERIFY(qIsNaN(group.cntFdes()->rawValue().toDouble()));
    sendForce("ForceN", -0.25f);
    sendForce("ForceN", 9.0f, MAV_COMP_ID_CAMERA);
    QCOMPARE(group.forceN()->rawValue().toDouble(), -0.25);
    sendMode(30);
    QTRY_VERIFY_WITH_TIMEOUT(group.contactMode(), TestTimeout::longMs());
    sendForce("CntFdes", 2.5f);
    QCOMPARE(group.cntFdes()->rawValue().toDouble(), 2.5);
    sendForce("ForceN", qQNaN());
    QVERIFY(qIsNaN(group.forceN()->rawValue().toDouble()));
    sendForce("ForceN", 0.0f);
    group._forceAt = group._fdesAt + 200;
    group._expireForces(group._fdesAt + 1000);
    QVERIFY(qIsNaN(group.cntFdes()->rawValue().toDouble()));
    QCOMPARE(group.forceN()->rawValue().toDouble(), 0.0);
    group._expireForces(group._forceAt + 1000);
    QVERIFY(qIsNaN(group.forceN()->rawValue().toDouble()));
    sendForce("ForceN", 1.0f);
    sendForce("CntFdes", 1.25f);
    QCOMPARE(group.cntFdes()->rawValue().toDouble(), 1.25);
    sendMode(5);
    QTRY_VERIFY_WITH_TIMEOUT(!group.contactMode(), TestTimeout::longMs());
    QVERIFY(qIsNaN(group.cntFdes()->rawValue().toDouble()));
    group._parametersReady(false);
    QVERIFY(qIsNaN(group.forceN()->rawValue().toDouble()));
}

namespace {
void receiveNamedValue(M22FactGroup& group, Vehicle* vehicle, const char* name, float value, quint32 timestamp,
                       int component = MAV_COMP_ID_AUTOPILOT1)
{
    mavlink_named_value_float_t data{};
    qstrncpy(data.name, name, sizeof(data.name));
    data.time_boot_ms = timestamp;
    data.value = value;
    mavlink_message_t msg{};
    mavlink_msg_named_value_float_encode(vehicle->id(), component, &msg, &data);
    group.handleMessage(vehicle, msg);
}

void receiveFloatParameter(M22FactGroup& group, Vehicle* vehicle, const char* name, float value)
{
    mavlink_param_value_t param{};
    qstrncpy(param.param_id, name, sizeof(param.param_id));
    param.param_type = MAV_PARAM_TYPE_REAL32;
    param.param_value = value;
    param.param_index = UINT16_MAX;
    mavlink_message_t msg{};
    mavlink_msg_param_value_encode(vehicle->id(), vehicle->defaultComponentId(), &msg, &param);
    vehicle->parameterManager()->mavlinkMessageReceived(msg);
    group.handleMessage(vehicle, msg);
}
}  // namespace

void M22FactGroupTest::_forceCalibrationSupport()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    auto* cal = group.forceCalibration();
    auto* pm = _vehicle->parameterManager();
    pm->getParameter(-1, QStringLiteral("FRAME_CLASS"))->containerSetRawValue(7);
    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(24);
    receiveFloatParameter(group, _vehicle, "TTLT_ENABLE", 1);
    group._parametersReady(true);
    QVERIFY(group.recognized());
    QVERIFY(!cal->supported());
    receiveNamedValue(group, _vehicle, "FrcCalS", 1, 1);
    QVERIFY(!cal->busy());
    receiveFloatParameter(group, _vehicle, "TTLT_FRC_BZ", 0);
    group._parametersReady(true);
    QVERIFY(cal->supported());
    QVERIFY(!cal->canStart());
    receiveNamedValue(group, _vehicle, "ForceN", 0, 2);
    QVERIFY(cal->canStart());
    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(0);
    group._parametersReady(true);
    QVERIFY(!cal->supported());
    QVERIFY(!cal->canStart());
}

void M22FactGroupTest::_forceCalibrationSequence()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    group._recognized = true;
    auto* cal = group.forceCalibration();
    cal->setSupported(true);
    const auto state = [&](int code, quint32 stamp) { receiveNamedValue(group, _vehicle, "FrcCalS", code, stamp); };
    state(1, 100);
    receiveNamedValue(group, _vehicle, "ForceN", 0.125f, 100);
    receiveNamedValue(group, _vehicle, "FrcRaw", -1.25f, 100);
    receiveNamedValue(group, _vehicle, "PitTrue", 4.5f, 100);
    QCOMPARE(cal->pitch(), 4.5);
    QCOMPARE(group.frcRaw()->rawValue().toDouble(), -1.25);
    QVERIFY(cal->canConfirm());
    QVERIFY(!cal->canStart());
    state(11, 200);
    QVERIFY(!cal->canConfirm());
    receiveNamedValue(group, _vehicle, "FrcCalP", 61, 200);
    QCOMPARE(cal->progress(), 61.);
    receiveNamedValue(group, _vehicle, "FrcCalP", 0, 300);
    receiveNamedValue(group, _vehicle, "FrcCalP", 85, 250);  // Delayed progress before the reset.
    receiveNamedValue(group, _vehicle, "FrcCalP", 101, 350);
    QCOMPARE(cal->progress(), 0.);
    state(2, 400);
    state(11, 200);
    QCOMPARE(cal->state(), 2);
    state(12, 500);
    state(2, 600);  // Retry the same pose after noise.
    QVERIFY(cal->canConfirm());
    state(12, 700);
    state(3, 800);
    state(13, 900);
    // Simulate the FC's one-shot success status and parameter replies.
    state(20, 1000);
    QVERIFY(!cal->resultsReady());
    QCOMPARE(cal->progress(), 100.);
    receiveFloatParameter(group, _vehicle, "TTLT_FRC_MASS", 0.142f);
    receiveFloatParameter(group, _vehicle, "TTLT_FRC_OFS", 0.34f);
    QVERIFY(!cal->resultsReady());
    receiveFloatParameter(group, _vehicle, "TTLT_FRC_BZ", -0.028f);
    QVERIFY(cal->resultsReady());
    state(0, 11000);
    QCOMPARE(cal->outcome(), 20);
    QVERIFY(cal->resultsReady());
    state(1, 12000);
    QVERIFY(!cal->resultsReady());
    state(11, 12200);
    state(21, 13000);
    state(0, 23000);
    QCOMPARE(cal->outcome(), 21);
    QVERIFY(!cal->resultsReady());
    QVERIFY(!_vehicle->parameterManager()->pendingWrites());
}

void M22FactGroupTest::_forceCalibrationGuards()
{
    QVERIFY(_vehicle && _mockLink);
    M22FactGroup group(_vehicle);
    group._recognized = true;
    auto* cal = group.forceCalibration();
    cal->setSupported(true);
    receiveNamedValue(group, _vehicle, "FrcCalS", 1, 1, MAV_COMP_ID_CAMERA);
    receiveNamedValue(group, _vehicle, "FrcCalS", 1.5f, 2);
    receiveNamedValue(group, _vehicle, "FrcCalS", 9, 3);
    receiveNamedValue(group, _vehicle, "FrcCalS", qQNaN(), 4);
    QVERIFY(!cal->busy());
    cal->start();
    QVERIFY(!cal->pending());
    receiveNamedValue(group, _vehicle, "FrcCalS", 2, 5);
    QVERIFY(!cal->canConfirm());
    QVERIFY(cal->canCancel());
    receiveNamedValue(group, _vehicle, "ForceN", 0, 5);
    cal->confirm(1);
    QVERIFY(!cal->pending());
    QVERIFY(cal->canConfirm());
    cal->_pending = M22ForceCalibration::Confirm;
    QVERIFY(!cal->canConfirm());
    cal->_commandResult(_vehicle->id(), MAV_COMP_ID_CAMERA, MAV_CMD_USER_2, MAV_RESULT_ACCEPTED, 0);
    QVERIFY(cal->pending());
    cal->_commandResult(_vehicle->id(), _vehicle->defaultComponentId(), MAV_CMD_USER_2, MAV_RESULT_TEMPORARILY_REJECTED,
                        Vehicle::MavCmdResultCommandResultOnly);
    QCOMPARE(cal->state(), 2);
    QVERIFY(cal->canConfirm());
    cal->_stateAt = -1;
    QVERIFY(cal->stale());
    QVERIFY(!cal->canConfirm());
    QVERIFY(cal->canCancel());
    receiveNamedValue(group, _vehicle, "FrcCalS", 2, 6);
    QVERIFY(!cal->stale());
    receiveNamedValue(group, _vehicle, "FrcRaw", 1.5f, 6);
    group._expireForces(group._clock.elapsed() + 1200);
    QVERIFY(qIsNaN(group.frcRaw()->rawValue().toDouble()));
    QVERIFY(!cal->canConfirm());
    cal->_pending = M22ForceCalibration::Cancel;
    cal->_commandResult(_vehicle->id(), _vehicle->defaultComponentId(), MAV_CMD_USER_2, MAV_RESULT_ACCEPTED,
                        Vehicle::MavCmdResultCommandResultOnly);
    QVERIFY(!cal->busy());
    QVERIFY(!cal->canStart());
    receiveNamedValue(group, _vehicle, "ForceN", 0, 7);
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_chan(_vehicle->id(), _vehicle->defaultComponentId(), _mockLink->mavlinkChannel(), &msg,
                                    _vehicle->vehicleType(), MAV_AUTOPILOT_ARDUPILOTMEGA, MAV_MODE_FLAG_SAFETY_ARMED, 0,
                                    MAV_STATE_ACTIVE);
    _mockLink->respondWithMavlinkMessage(msg);
    QTRY_VERIFY_WITH_TIMEOUT(_vehicle->armed(), TestTimeout::longMs());
    QVERIFY(!cal->canStart());
    cal->start();
    QVERIFY(!cal->pending());
    group._parametersReady(false);
    QVERIFY(!cal->supported());
    QVERIFY(cal->messages().isEmpty());
}

UT_REGISTER_TEST(M22FactGroupTest, TestLabel::Integration, TestLabel::Vehicle)
