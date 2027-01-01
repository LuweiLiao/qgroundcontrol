#include "M22FactGroupTest.h"

#include <QtCore/QScopeGuard>

#include "FirmwarePlugin.h"
#include "M22FactGroup.h"
#include "M22StatusTextZh.h"
#include "MAVLinkLib.h"
#include "ParameterManager.h"
#include "StatusTextHandler.h"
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

void M22FactGroupTest::_lidarCalibrationSupport()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    auto* cal = group.lidarCalibration();
    auto* pm = _vehicle->parameterManager();
    pm->getParameter(-1, QStringLiteral("FRAME_CLASS"))->containerSetRawValue(7);
    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(24);
    receiveFloatParameter(group, _vehicle, "TTLT_ENABLE", 1);
    group._parametersReady(true);
    QVERIFY(group.recognized());
    // Dual-LiDAR calibration requires no extra FCU parameter and stays visible offline for diagnostics.
    QVERIFY(cal->supported());
    QVERIFY(!cal->online());
    QVERIFY(!cal->canStart());

    // Wrong component IDs must be ignored while compid=191 brings the companion online.
    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 100, MAV_COMP_ID_AUTOPILOT1);
    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 100, MAV_COMP_ID_CAMERA);
    QVERIFY(!cal->online());

    receiveNamedValue(group, _vehicle, "LdrReady", 0x27, 200, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(cal->online());
    QVERIFY(cal->leftOnline());
    QVERIFY(cal->rightOnline());
    QVERIFY(cal->ptpLocked());
    QVERIFY(!cal->still());
    QVERIFY(cal->fcuSeen());
    QVERIFY(cal->canStart());  // Start requires Left + Right + PTP + disarmed; stillness is checked at Confirm.

    // Missing PTP blocks Start.
    receiveNamedValue(group, _vehicle, "LdrReady", 0x23, 300, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(!cal->ptpLocked());
    QVERIFY(!cal->canStart());

    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(0);
    group._parametersReady(true);
    QVERIFY(!cal->supported());
    QVERIFY(!cal->online());
}

void M22FactGroupTest::_lidarCalibrationSequence()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    group._recognized = true;
    auto* cal = group.lidarCalibration();
    cal->setSupported(true);

    const auto sendComp = [&](const char* name, float value, quint32 stamp) {
        receiveNamedValue(group, _vehicle, name, value, stamp, MAV_COMP_ID_ONBOARD_COMPUTER);
    };

    sendComp("LdrReady", 0x2F, 100);  // Left + Right + PTP + Still + FCU
    sendComp("LdrCalS", 0, 100);
    sendComp("LdrPitch", -0.4f, 100);
    sendComp("LdrRoll", -0.5f, 100);
    sendComp("LdrSyncU", 42.5f, 100);
    QVERIFY(cal->online());
    QVERIFY(cal->canStart());
    QVERIFY(qAbs(cal->pitch() - (-0.4)) < 1e-4);
    QCOMPARE(cal->roll(), -0.5);
    QCOMPARE(cal->syncUs(), 42.5);

    // Pose 1 wait -> sample -> progress reset (shake) -> out-of-order rejected -> pose 2..4 -> solving -> success.
    sendComp("LdrCalS", 1, 200);
    QVERIFY(cal->canConfirm());
    QVERIFY(!cal->canStart());
    sendComp("LdrCalS", 11, 300);
    QVERIFY(!cal->canConfirm());
    sendComp("LdrCalP", 65.0f, 300);
    QCOMPARE(cal->progress(), 65.0);
    sendComp("LdrCalP", 0.0f, 400);
    sendComp("LdrCalP", 80.0f, 350);   // Delayed older progress before shake reset.
    sendComp("LdrCalP", 105.0f, 450);  // Out-of-range progress ignored.
    QCOMPARE(cal->progress(), 0.0);

    sendComp("LdrCalS", 2, 500);
    sendComp("LdrCalS", 11, 300);  // Delayed old state ignored.
    QCOMPARE(cal->state(), 2);
    sendComp("LdrCalS", 12, 600);
    sendComp("LdrCalS", 2, 700);   // Retry pose 2 after insufficient yaw diff.
    QVERIFY(cal->canConfirm());
    sendComp("LdrCalS", 12, 800);
    sendComp("LdrCalS", 3, 900);
    sendComp("LdrCalS", 13, 1000);
    sendComp("LdrCalS", 4, 1100);
    sendComp("LdrPitch", 31.2f, 1100);
    QVERIFY(qAbs(cal->pitch() - 31.2) < 1e-4);
    sendComp("LdrCalS", 14, 1200);
    sendComp("LdrCalS", 19, 1300);
    QVERIFY(cal->busy());
    QVERIFY(!cal->canConfirm());
    QVERIFY(cal->canCancel());
    sendComp("LdrCalP", 55.0f, 1400);
    QCOMPARE(cal->progress(), 55.0);

    // Transition to Success + 7 quality metrics.
    sendComp("LdrCalS", 20, 1500);
    QCOMPARE(cal->outcome(), 20);
    QCOMPARE(cal->progress(), 100.0);
    QVERIFY(!cal->resultsReady());
    sendComp("LdrMedB", 11.52f, 1500);
    sendComp("LdrMedA", 3.87f, 1500);
    sendComp("LdrSideB", 34.42f, 1500);
    sendComp("LdrSideA", 4.26f, 1500);
    sendComp("LdrRotD", 0.77f, 1500);
    sendComp("LdrTrnM", 26.0f, 1500);
    QVERIFY(!cal->resultsReady());
    sendComp("LdrGravD", 0.67f, 1500);
    QVERIFY(cal->resultsReady());
    QVERIFY(qAbs(cal->medAfter() - 3.87) < 0.01);
    QVERIFY(qAbs(cal->sideAfter() - 4.26) < 0.01);

    // Returning to Idle preserves last outcome & quality metrics until a new calibration starts.
    sendComp("LdrCalS", 0, 2000);
    QCOMPARE(cal->outcome(), 20);
    QVERIFY(cal->resultsReady());

    // Starting a new run clears old results; Failed outcome retains its metrics.
    sendComp("LdrCalS", 1, 2500);
    QVERIFY(!cal->resultsReady());
    // Stale metric arriving during WaitPose1 must be ignored.
    sendComp("LdrMedB", 99.0f, 2500);
    sendComp("LdrMedA", 99.0f, 2500);
    sendComp("LdrSideB", 99.0f, 2500);
    sendComp("LdrSideA", 99.0f, 2500);
    sendComp("LdrRotD", 1.0f, 2500);
    sendComp("LdrTrnM", 1.0f, 2500);
    sendComp("LdrGravD", 0.1f, 2500);
    QVERIFY(!cal->resultsReady());

    // Metrics arriving during Solving (UDP reorder before LdrCalS=21) stay hidden until Failed arrives.
    sendComp("LdrCalS", 19, 2800);
    sendComp("LdrMedB", 12.0f, 2900);
    sendComp("LdrMedA", 14.5f, 2900);
    sendComp("LdrSideB", 34.0f, 2900);
    sendComp("LdrSideA", 26.0f, 2900);
    sendComp("LdrRotD", 1.2f, 2900);
    sendComp("LdrTrnM", 15.0f, 2900);
    sendComp("LdrGravD", 0.3f, 2900);
    QVERIFY(!cal->resultsReady());
    sendComp("LdrCalS", 21, 3000);
    QCOMPARE(cal->outcome(), 21);
    QCOMPARE(cal->progress(), 0.0);
    QVERIFY(cal->resultsReady());
    QVERIFY(qAbs(cal->sideAfter() - 26.0) < 0.01);
}

void M22FactGroupTest::_lidarCalibrationGuards()
{
    QVERIFY(_vehicle && _mockLink);
    M22FactGroup group(_vehicle);
    group._recognized = true;
    auto* cal = group.lidarCalibration();
    cal->setSupported(true);

    // Invalid state/mask values ignored.
    receiveNamedValue(group, _vehicle, "LdrCalS", 1.5f, 1, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrCalS", 9, 2, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrCalS", qQNaN(), 3, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrReady", 99, 4, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(!cal->online());
    QVERIFY(!cal->busy());

    // WaitPose2 requires stillness for Confirm, and rejects mismatched pose arguments.
    receiveNamedValue(group, _vehicle, "LdrReady", 0x27, 10, MAV_COMP_ID_ONBOARD_COMPUTER);  // Not still
    receiveNamedValue(group, _vehicle, "LdrCalS", 2, 10, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(!cal->canConfirm());
    QVERIFY(cal->canCancel());

    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 20, MAV_COMP_ID_ONBOARD_COMPUTER);  // Still
    QVERIFY(cal->canConfirm());
    cal->confirm(1);  // Wrong pose ignored
    QVERIFY(!cal->pending());

    // ACK iron rule: wrong compid ignored; rejected ACK clears pending without advancing state.
    cal->_pending = M22LidarCalibration::Confirm;
    QVERIFY(!cal->canConfirm());
    cal->_commandResult(_vehicle->id(), MAV_COMP_ID_AUTOPILOT1, MAV_CMD_USER_3, MAV_RESULT_ACCEPTED, 0);
    QVERIFY(cal->pending());
    cal->_commandResult(_vehicle->id(), MAV_COMP_ID_ONBOARD_COMPUTER, MAV_CMD_USER_3, MAV_RESULT_TEMPORARILY_REJECTED,
                        Vehicle::MavCmdResultCommandResultOnly);
    QCOMPARE(cal->state(), 2);
    QVERIFY(!cal->pending());
    QVERIFY(cal->canConfirm());

    // Stale active guard disables Confirm while keeping Cancel available; stale Cancel timeout exits locally.
    cal->_stateAt = -1;
    QVERIFY(cal->stale());
    QVERIFY(!cal->canConfirm());
    QVERIFY(cal->canCancel());
    // Stale LiDAR calibration must NOT permanently block force calibration.
    group.forceCalibration()->setSupported(true);
    receiveNamedValue(group, _vehicle, "ForceN", 0.0f, 20);
    QVERIFY(group.forceCalibration()->canStart());
    cal->_pending = M22LidarCalibration::Cancel;
    cal->_commandResult(_vehicle->id(), MAV_COMP_ID_ONBOARD_COMPUTER, MAV_CMD_USER_3, 0,
                        Vehicle::MavCmdResultFailureNoResponseToCommand);
    QVERIFY(!cal->busy());
    QCOMPARE(cal->state(), 0);

    // Non-stale active LiDAR calibration blocks force calibration (mutual exclusion).
    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 25, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrCalS", 2, 25, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(!group.forceCalibration()->canStart());

    // Accepted Cancel transitions cleanly back to Idle.
    cal->_pending = M22LidarCalibration::Cancel;
    cal->_commandResult(_vehicle->id(), MAV_COMP_ID_ONBOARD_COMPUTER, MAV_CMD_USER_3, MAV_RESULT_ACCEPTED,
                        Vehicle::MavCmdResultCommandResultOnly);
    QVERIFY(!cal->busy());
    QCOMPARE(cal->state(), 0);

    // Daemon restart recovery: smaller bootMs accepted once prior state is older than onlineTimeoutMs (3000 ms).
    cal->_stateAt = group._clock.elapsed() - 3500;
    cal->_readyAt = group._clock.elapsed() - 3500;
    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 5, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrCalS", 1, 5, MAV_COMP_ID_ONBOARD_COMPUTER);
    QCOMPARE(cal->state(), 1);
    cal->_pending = M22LidarCalibration::Cancel;
    cal->_commandResult(_vehicle->id(), MAV_COMP_ID_ONBOARD_COMPUTER, MAV_CMD_USER_3, MAV_RESULT_ACCEPTED,
                        Vehicle::MavCmdResultCommandResultOnly);
    QCOMPARE(cal->state(), 0);

    // STATUSTEXT filter: only compid=191 with "M22 LidarCal:" prefix is recorded, capped at 40 entries.
    emit _vehicle->textMessageReceived(_vehicle->id(), MAV_COMP_ID_AUTOPILOT1, MAV_SEVERITY_INFO,
                                       QStringLiteral("M22 LidarCal: wrong comp"), {});
    emit _vehicle->textMessageReceived(_vehicle->id(), MAV_COMP_ID_ONBOARD_COMPUTER, MAV_SEVERITY_INFO,
                                       QStringLiteral("Unrelated message"), {});
    const int baseCount = cal->messages().size();
    for (int i = 0; i < 45; ++i) {
        emit _vehicle->textMessageReceived(_vehicle->id(), MAV_COMP_ID_ONBOARD_COMPUTER, MAV_SEVERITY_INFO,
                                           QStringLiteral("M22 LidarCal: msg %1").arg(i), {});
    }
    QCOMPARE(cal->messages().size(), 40);
    QCOMPARE(cal->messages().last(), QStringLiteral("M22 LidarCal: msg 44"));
    QVERIFY(baseCount >= 0);

    // Armed vehicle hard-locks Start.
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

void M22FactGroupTest::_navStatusTelemetryAndSummary()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    auto* nav = group.navStatus();
    auto* pm = _vehicle->parameterManager();

    // Companion status arriving BEFORE parametersReady must be cached and emit summary once M22 is recognized.
    const quint32 healthyMask =
        (1U << 0) | (1U << 1) | (1U << 2) | (1U << 3) | (1U << 4) | (1U << 5) |
        (3U << 6) | (1U << 9) | (1U << 10) | (1U << 11) | (1U << 12) |
        (1U << 13) | (1U << 14) | (1U << 15) | (1U << 17) | (1U << 18) | (1U << 23);
    receiveNamedValue(group, _vehicle, "RKSysSt", static_cast<float>(healthyMask), 1000, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "CalVer", 3.0f, 1000, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LioHz", 50.0f, 1000, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "RKTemp", 51.5f, 1000, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(nav->statusFresh());
    QVERIFY(nav->rkOnline());
    QCOMPARE(nav->mode(), 3);
    QCOMPARE(nav->severityLevel(), 1);
    QVERIFY(nav->leftOnline() && nav->rightOnline() && nav->ptpLocked() && nav->calLoaded());
    QCOMPARE(nav->calVersion(), 3);
    QVERIFY(qAbs(nav->lioHz() - 50.0) < 0.01);

    auto* handler = _vehicle->findChild<StatusTextHandler*>();
    QVERIFY(handler);
    const int beforeMsgs = handler->messages().size();

    pm->getParameter(-1, QStringLiteral("FRAME_CLASS"))->containerSetRawValue(7);
    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(24);
    receiveFloatParameter(group, _vehicle, "TTLT_ENABLE", 1);
    group._parametersReady(true);
    QVERIFY(nav->supported());
    QCOMPARE(handler->messages().size(), beforeMsgs + 1);
    QVERIFY(handler->messages().last()->getText().startsWith(QStringLiteral("M22 机载：")));

    // Decode FCU M22EkfSrc (SRC2, all 5 axes LIO2=2, fused bits 12..16, origin bit 17, core 1, cal interlock bit 23).
    const quint32 ekfMask =
        2U | (2U << 2) | (2U << 4) | (2U << 6) | (2U << 8) | (2U << 10) |
        (1U << 12) | (1U << 13) | (1U << 14) | (1U << 15) | (1U << 16) |
        (1U << 17) | (1U << 20) | (1U << 23);
    receiveNamedValue(group, _vehicle, "M22EkfSrc", static_cast<float>(ekfMask), 1100, MAV_COMP_ID_AUTOPILOT1);
    QVERIFY(nav->ekfSrcFresh());
    QCOMPARE(nav->ekfActiveSet(), 2);
    QCOMPARE(nav->ekfPrimaryCore(), 1);
    QCOMPARE(nav->ekfPosXyText(), QStringLiteral("LIO2"));
    QCOMPARE(nav->ekfPosZText(), QStringLiteral("LIO2"));
    QVERIFY(nav->ekfPosXyFused() && nav->ekfOriginValid() && nav->fcuCalInterlock());
    QVERIFY(!nav->ekfHeightFallback());

    // Height fallback bit 18 -> degrades overall severity!
    receiveNamedValue(group, _vehicle, "M22EkfSrc", static_cast<float>(ekfMask | (1U << 18)), 1200, MAV_COMP_ID_AUTOPILOT1);
    QVERIFY(nav->ekfHeightFallback());
    QCOMPARE(nav->severityLevel(), 4);
}

void M22FactGroupTest::_lidarCalibrationHardening()
{
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    group._recognized = true;
    auto* cal = group.lidarCalibration();
    cal->setSupported(true);

    // P0-12: LdrReady expiring must clear leftOnline/rightOnline/ptpLocked even while LdrCalS is fresh!
    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 100, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrCalS", 0, 100, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(cal->leftOnline() && cal->rightOnline() && cal->ptpLocked() && cal->fcuSeen());
    cal->_readyAt = group._clock.elapsed() - 3500;
    receiveNamedValue(group, _vehicle, "LdrCalS", 0, 200, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(cal->online());
    QCOMPARE(cal->readyMask(), 0);
    QVERIFY(!cal->leftOnline());
    QVERIFY(!cal->canStart());

    // Missing fcuSeen bit (0x07 instead of 0x27) must block Start.
    receiveNamedValue(group, _vehicle, "LdrReady", 0x07, 300, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(!cal->fcuSeen());
    QVERIFY(!cal->canStart());

    // LdrCalS=5 (Switching) & LdrCalS=6 (Restoring) supported cleanly and hold interlockActive even if stale (P0-13)!
    receiveNamedValue(group, _vehicle, "LdrReady", 0x2F, 400, MAV_COMP_ID_ONBOARD_COMPUTER);
    receiveNamedValue(group, _vehicle, "LdrCalS", 5, 400, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(cal->switching() && cal->busy() && cal->interlockActive());
    cal->_stateAt = -1;
    QVERIFY(cal->stale());
    QVERIFY(cal->interlockActive());  // Tilt/param interlock MUST NOT drop on transient telemetry timeout!
    receiveNamedValue(group, _vehicle, "LdrCalS", 6, 500, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(cal->restoring() && cal->busy());
    receiveNamedValue(group, _vehicle, "LdrCalS", 0, 600, MAV_COMP_ID_ONBOARD_COMPUTER);
    QVERIFY(!cal->busy() && !cal->interlockActive());
}

void M22FactGroupTest::_lio2ParameterLabels()
{
    QVERIFY(_vehicle);
    auto* pm = _vehicle->parameterManager();
    M22FactGroup group(_vehicle);
    pm->getParameter(-1, QStringLiteral("FRAME_CLASS"))->containerSetRawValue(7);
    pm->getParameter(-1, QStringLiteral("FRAME_TYPE"))->containerSetRawValue(24);
    receiveFloatParameter(group, _vehicle, "TTLT_ENABLE", 1);
    receiveFloatParameter(group, _vehicle, "LIO2_TYPE", 1);
    auto* posxy = pm->getParameter(-1, QStringLiteral("EK3_SRC2_POSXY"));
    posxy->setMetaData(new FactMetaData(posxy->type(), posxy));
    posxy->setEnumInfo({"None", "GPS", "ExternalNav"}, {0, 3, 6});
    auto* yaw = pm->getParameter(-1, QStringLiteral("EK3_SRC2_YAW"));
    yaw->setMetaData(new FactMetaData(yaw->type(), yaw));
    yaw->setEnumInfo({"Compass", "ExternalNav", "GSF"}, {1, 6, 8});

    group._parametersReady(true);
    QVERIFY(posxy->enumValues().contains(9));
    QVERIFY(yaw->enumValues().contains(8));
    QVERIFY(yaw->enumValues().contains(9));
    QCOMPARE(yaw->enumStrings().at(yaw->enumValues().indexOf(8)), QStringLiteral("GSF"));
}


void M22FactGroupTest::_statusTextLocalizationAndNavEvents()
{
    // 1. Direct M22StatusTextZh translation coverage across failover, tilt, RK/LIO2, cal, contact, CG, PreArm, APM core
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 EKF: LIO2 lost >1.5s -> SRC3 Baro + AltHold")),
             QStringLiteral("M22 导航：双雷达定位丢失超 1.5 秒，已切气压计+纯陀螺并转定高模式"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 EKF: switched to SRC3 Baro+Gyro")),
             QStringLiteral("M22 导航：融合源已切换至 SRC3（气压计高度 + 纯陀螺航向）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 EKF: LIO2 stream lost -> SRC2 MoCap")),
             QStringLiteral("M22 导航：双雷达定位数据断流，已无缝切换至 SRC2 动捕"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 EKF: LIO2 healthy on ground -> SRC1 LIO2")),
             QStringLiteral("M22 导航：地面双雷达定位已恢复，自动切回 SRC1 (LIO2)"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22: levelling to zero (EKF failsafe)")),
             QStringLiteral("M22 变姿：定位保护触发，机身姿态正在自动回零"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("EKF Failsafe: changed to Altitude Hold Mode")),
             QStringLiteral("EKF 定位保护：已自动切换至定高模式 (AltHold)"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("EKF Failsafe Cleared")),
             QStringLiteral("EKF 定位保护已解除"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("EKF variance: position lost")),
             QStringLiteral("EKF 位置估计丢失！"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("PreArm: Need Position Estimate")),
             QStringLiteral("起飞前检查：缺少有效位置估计（请等待 LIO2 定位就绪）"));
    QVERIFY(M22StatusTextZh::isPreArmMessage(QStringLiteral("起飞前检查：缺少有效位置估计")));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("PreArm: LiDAR calibration active")),
             QStringLiteral("起飞前检查：双雷达正在标定，禁止解锁"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("Arm: Accels inconsistent")),
             QStringLiteral("解锁检查：多加速度计读数不一致"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("Mode change to TiltContact failed: M22: TiltContact needs online force sensor")),
             QStringLiteral("切换至倾转接触 (TiltContact)失败：M22 提示：倾转接触 (TiltContact) 需要力传感器在线"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 LIO: Ready 50Hz, dual lidar, PTP OK")),
             QStringLiteral("激光定位：已就绪（50 Hz 双雷达 + PTP 同步正常）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 LIO: Persistent jump detected, TX stopped")),
             QStringLiteral("激光定位：检测到持续位姿跳变，已立即停止发送"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 Map: Saved 44.8k pts (25mm)")),
             QStringLiteral("M22 建图：已保存点云地图 44.8k 点（体素 25 mm）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 Contact: engaged (5.2N)")),
             QStringLiteral("M22 接触：已建立稳定接触（当前力 5.2 N）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 Contact: overload 12.5N! Center stick")),
             QStringLiteral("M22 接触：接触力过载（12.5 N）！请立即将摇杆回中"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 CG: X=+31.1mm Y=+1.3mm (spr 0.7mm)")),
             QStringLiteral("M22 重心估计：X=+31.1 mm，Y=+1.3 mm（离散度 0.7 mm）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 ForceCal: OK ofs=-0.12 m=0.145 bz=0.012")),
             QStringLiteral("力传感器校准：成功（零偏=-0.12 N，质量=0.145 kg，横向补偿=0.012）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 LidarCal: OK v4 10.7->4.2 side 34.2->5.3mm")),
             QStringLiteral("双雷达校准：通过！新外参 V4（总体残差 10.7→4.2 mm，侧墙 34.2→5.3 mm）"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("RC12: TriTilt Return To Zero HIGH")),
             QStringLiteral("通道 RC12：M22 一键回零 切至高位"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("Radio Failsafe - Land")),
             QStringLiteral("遥控器失控保护触发：正在降落"));
    // Already-Chinese and unknown strings pass through unchanged
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("M22 机载：原样保留")),
             QStringLiteral("M22 机载：原样保留"));
    QCOMPARE(M22StatusTextZh::translate(QStringLiteral("Custom sensor XYZ 123")),
             QStringLiteral("Custom sensor XYZ 123"));

    // 2. End-to-end Vehicle STATUSTEXT: raw English preserved on signal, Chinese in StatusTextHandler / PreArm / M22NavStatus
    QVERIFY(_vehicle);
    M22FactGroup group(_vehicle);
    auto* nav = group.navStatus();
    auto* handler = _vehicle->findChild<StatusTextHandler*>();
    QVERIFY(handler);

    QString lastRawSignal;
    auto conn = connect(_vehicle, &Vehicle::textMessageReceived, this,
                        [&](int, int, int, const QString& text, const QString&) { lastRawSignal = text; });
    auto disconnectGuard = qScopeGuard([&]() { disconnect(conn); });

    const auto injectStatusText = [&](uint8_t compId, uint8_t sev, const char* txt) {
        mavlink_message_t msg{};
        mavlink_msg_statustext_pack(_vehicle->id(), compId, &msg, sev, txt, 0, 0);
        handler->mavlinkMessageReceived(msg);
    };

    injectStatusText(MAV_COMP_ID_AUTOPILOT1, MAV_SEVERITY_CRITICAL, "M22 EKF: LIO2 lost >1.5s -> SRC3 Baro + AltHold");
    QCOMPARE(lastRawSignal, QStringLiteral("M22 EKF: LIO2 lost >1.5s -> SRC3 Baro + AltHold"));
    QCOMPARE(handler->messages().last()->getText(),
             QStringLiteral("M22 导航：双雷达定位丢失超 1.5 秒，已切气压计+纯陀螺并转定高模式"));
    QCOMPARE(nav->recentEvents().last(),
             QStringLiteral("M22 导航：双雷达定位丢失超 1.5 秒，已切气压计+纯陀螺并转定高模式"));

    injectStatusText(MAV_COMP_ID_AUTOPILOT1, MAV_SEVERITY_WARNING, "M22: levelling to zero (EKF failsafe)");
    QCOMPARE(nav->recentEvents().last(), QStringLiteral("M22 变姿：定位保护触发，机身姿态正在自动回零"));

    injectStatusText(MAV_COMP_ID_ONBOARD_COMPUTER, MAV_SEVERITY_INFO, "M22 Map: Saved 44.8k pts (25mm)");
    QCOMPARE(nav->recentEvents().last(), QStringLiteral("M22 建图：已保存点云地图 44.8k 点（体素 25 mm）"));

    injectStatusText(MAV_COMP_ID_AUTOPILOT1, MAV_SEVERITY_CRITICAL, "PreArm: Need Position Estimate");
    QCOMPARE(lastRawSignal, QStringLiteral("PreArm: Need Position Estimate"));
    QCOMPARE(_vehicle->prearmError(), QStringLiteral("起飞前检查：缺少有效位置估计（请等待 LIO2 定位就绪）"));

    // 3. M22NavStatus SRC3 (Baro+Gyro), compass-off yaw text, and LIO fault code 13
    auto* pm = _vehicle->parameterManager();
    receiveFloatParameter(group, _vehicle, "COMPASS_ENABLE", 0);
    receiveFloatParameter(group, _vehicle, "EK3_SRC3_POSXY", 0);
    receiveFloatParameter(group, _vehicle, "EK3_SRC3_POSZ", 1);
    receiveFloatParameter(group, _vehicle, "EK3_SRC3_YAW", 0);
    // SRC3 (set=3), all axis codes=0 (Baro for PosZ, None/Gyro for Yaw)
    const quint32 src3Mask = 3U | (1U << 14) | (1U << 17);
    receiveNamedValue(group, _vehicle, "M22EkfSrc", static_cast<float>(src3Mask), 2000, MAV_COMP_ID_AUTOPILOT1);
    QCOMPARE(nav->ekfActiveSet(), 3);
    QCOMPARE(nav->ekfPosZText(), QStringLiteral("气压计"));
    QCOMPARE(nav->ekfYawText(), QStringLiteral("纯陀螺 (无罗盘)"));
    QCOMPARE(nav->src3ConfigText(), QStringLiteral("气压+纯陀螺"));

    receiveNamedValue(group, _vehicle, "LioFault", 13.0f, 2000, MAV_COMP_ID_ONBOARD_COMPUTER);
    QCOMPARE(nav->lioFaultText(), QStringLiteral("定位跳变锁死（已停发）"));
}

void M22FactGroupTest::_contactStateAndSurfaceCurvature()
{
    QVERIFY(_vehicle && _mockLink);
    M22FactGroup group(_vehicle);
    group.initialize();
    group._recognized = true;
    const auto sendMode = [this](uint32_t mode) {
        mavlink_message_t msg{};
        mavlink_msg_heartbeat_pack_chan(_vehicle->id(), _vehicle->defaultComponentId(), _mockLink->mavlinkChannel(),
                                        &msg, _vehicle->vehicleType(), MAV_AUTOPILOT_ARDUPILOTMEGA,
                                        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, MAV_STATE_ACTIVE);
        _mockLink->respondWithMavlinkMessage(msg);
    };
    sendMode(M22FactGroup::tiltContactMode);
    QTRY_VERIFY_WITH_TIMEOUT(group.contactMode(), TestTimeout::longMs());
    QCOMPARE(group.contactStateText(), QStringLiteral("等待遥测"));
    QCOMPARE(group.contactStateLevel(), 3);

    auto sendF = [&](const char* name, float val) {
        mavlink_message_t msg{};
        mavlink_msg_named_value_float_pack(_vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &msg, 1000, name, val);
        group.handleMessage(_vehicle, msg);
    };

    // Contact states & sub-states
    sendF("CntSt", 0.0f);
    sendF("CntSub", 0.0f);
    QCOMPARE(group.contactStateText(), QStringLiteral("待命"));
    QCOMPARE(group.contactStateLevel(), 0);
    sendF("CntSub", 2.0f);
    QCOMPARE(group.contactStateText(), QStringLiteral("自动对正"));
    QCOMPARE(group.contactStateLevel(), 1);
    // R2-W4 #7: legacy CntSub dropout while CntSt=0 stays fresh must NOT downgrade BLOCKED to blue "接近"
    sendF("CntSub", 8.0f);
    QCOMPARE(group.contactStateText(), QStringLiteral("目标拒止"));
    QCOMPARE(group.contactStateLevel(), 3);
    group._cntSubAt = group._clock.elapsed() - 2000;
    QCOMPARE(group.contactStateText(), QStringLiteral("子状态中断"));
    QCOMPARE(group.contactStateLevel(), 3);

    sendF("CntSt", 1.0f);
    sendF("CntSub", 5.0f);
    QCOMPARE(group.contactStateText(), QStringLiteral("接触锁姿"));
    QCOMPARE(group.contactStateLevel(), 2);

    // Pipe curvature & angle
    sendF("AlnCls", 4.0f);
    sendF("AlnK1", 6.67f);
    sendF("AlnK2", 0.02f);
    sendF("AlnAng", -50.0f);
    sendF("AlnDP", -0.8f);
    sendF("AlnDY", 0.6f);
    sendF("AlnDpl", 0.45f);
    QVERIFY(group.surfaceValid());
    QVERIFY(group.surfaceAligned());
    QCOMPARE(group.surfaceClassText(), QStringLiteral("管道"));
    QCOMPARE(group.curvatureText(), QStringLiteral("6.67/m R15cm"));
    QCOMPARE(group.surfaceAngleText(), QStringLiteral("40.0°(俯)"));
    QCOMPARE(group.distanceText(), QStringLiteral("0.45m"));

    // R2-W4 #2 & R3-W4 P3: switching pipe -> plane without fresh curvature must clear old pipe K1/K2 (>150 ms old, guaranteed non-negative ts)
    if (group._clock.elapsed() < 200) {
        QTest::qWait(200 - static_cast<int>(group._clock.elapsed()));
    }
    const qint64 oldTs = group._clock.elapsed() - 200;
    group._alnK1At = oldTs;
    group._alnK2At = oldTs;
    QCOMPARE(group.curvatureText(), QStringLiteral("6.67/m R15cm"));
    sendF("AlnCls", 1.0f);
    QCOMPARE(group.surfaceClassText(), QStringLiteral("大平面"));
    QVERIFY(qIsNaN(group._alnK1.rawValue().toDouble()));
    QVERIFY(qIsNaN(group._alnK2.rawValue().toDouble()));
    QCOMPARE(group.curvatureText(), QStringLiteral("—"));

    // R2-W4 #1: legacy valid geometry expiring while AlnCls=1 keeps arriving must clear surfaceValid()
    group._alnDpAt = group._alnDyAt = group._alnAngAt = group._alnK1At = group._clock.elapsed() - 3000;
    sendF("AlnCls", 1.0f);
    QVERIFY(!group.surfaceValid());

    // Fail-closed clear on EDGE
    sendF("AlnCls", 3.0f);
    QVERIFY(!group.surfaceValid());
    QCOMPARE(group.surfaceClassText(), QStringLiteral("边缘/台阶"));
    QCOMPARE(group.alignDeltaText(), QStringLiteral("—"));
    QCOMPARE(group.curvatureText(), QStringLiteral("—"));

    // Native proprietary m22.xml #52202 M22_CONTACT_STATUS atomic decode
    mavlink_message_t nativeMsg{};
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2000, M22_CONTACT_STATE_CONTACT, M22_CONTACT_SUBSTATE_CONTACT,
        M22_SURFACE_CLASS_CYLINDER,
        M22_SURFACE_FLAG_VALID | M22_SURFACE_FLAG_STABLE | M22_SURFACE_FLAG_CURV_VALID | M22_SURFACE_FLAG_FRESH,
        1.85f, 1.80f, -30.0f, -30.0f, -0.4f, 0.3f, 0.35f, -30.0f, 60.0f,
        6.6667f, 0.0f, 0.12f, 0.22f, 0.008f);
    group.handleMessage(_vehicle, nativeMsg);
    QVERIFY(group.nativeContactProtocol());
    QCOMPARE(group.contactStateText(), QStringLiteral("接触锁姿"));
    QCOMPARE(group.surfaceClassText(), QStringLiteral("管道"));
    QCOMPARE(group.curvatureText(), QStringLiteral("6.67/m R15cm"));
    QCOMPARE(group.surfaceAngleText(), QStringLiteral("60.0°(俯)"));
    QCOMPARE(group.distanceText(), QStringLiteral("0.12m"));

    // Legacy NAMED_VALUE_FLOAT must NOT overwrite native #52202 while active
    sendF("CntSub", 0.0f);
    QCOMPARE(group.contactStateText(), QStringLiteral("接触锁姿"));

    // W4-03: BLOCKED substate must display orange warning "目标拒止", NOT "自动对正"
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2200, M22_CONTACT_STATE_APPROACH, M22_CONTACT_SUBSTATE_BLOCKED,
        M22_SURFACE_CLASS_EDGE, M22_SURFACE_FLAG_FRESH,
        0.0f, 0.0f, 0.0f, 0.0f, qQNaN(), qQNaN(), 1.2f, qQNaN(), qQNaN(),
        qQNaN(), qQNaN(), 0.42f, 0.05f, qQNaN());
    group.handleMessage(_vehicle, nativeMsg);
    QCOMPARE(group.contactStateText(), QStringLiteral("目标拒止"));
    QCOMPARE(group.contactStateLevel(), 3);

    // W4-02: PLANE_LARGE with VALID=0 & k1=NaN must NOT be valid and must NOT fabricate 0.00/m
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2400, M22_CONTACT_STATE_APPROACH, M22_CONTACT_SUBSTATE_STANDBY,
        M22_SURFACE_CLASS_PLANE_LARGE, M22_SURFACE_FLAG_FRESH,
        0.0f, 0.0f, 0.0f, 0.0f, qQNaN(), qQNaN(), 0.8f, qQNaN(), qQNaN(),
        qQNaN(), qQNaN(), 0.80f, 0.30f, qQNaN());
    group.handleMessage(_vehicle, nativeMsg);
    QVERIFY(!group.surfaceValid());
    QCOMPARE(group.curvatureText(), QStringLiteral("—"));
    QCOMPARE(group.curvatureRadiusText(), QStringLiteral("—"));

    // W4-09 & R2-W4 #5: native horiz_angle_deg must display directly even when align_dth_deg AND surface_angle_deg are NaN
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2600, M22_CONTACT_STATE_APPROACH, M22_CONTACT_SUBSTATE_FEED_FINE,
        M22_SURFACE_CLASS_PLANE_LARGE, M22_SURFACE_FLAG_VALID | M22_SURFACE_FLAG_FRESH,
        0.0f, 0.0f, -50.0f, -50.0f, qQNaN(), qQNaN(), 0.2f, qQNaN(), 40.0f,
        qQNaN(), qQNaN(), 0.45f, 0.30f, qQNaN());
    group.handleMessage(_vehicle, nativeMsg);
    QVERIFY(group.surfaceValid());
    QCOMPARE(group.surfaceAngleText(), QStringLiteral("40.0°"));
    QVERIFY(!group.surfaceAligned());

    // R2-W4 #3 & R3-W4 P2: fresh native contact_state=255 in Mode 30 must display "计划未激活" (level 3),
    // and if ONLY 255 was ever seen in this mode entry, stream silence (>=1500 ms) must report "遥测中断" (not "等待遥测")!
    group._contactSeenInMode = false;
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2700, M22_CONTACT_STATE_INACTIVE, M22_CONTACT_SUBSTATE_INACTIVE,
        M22_SURFACE_CLASS_NONE, M22_SURFACE_FLAG_FRESH,
        0.0f, qQNaN(), 0.0f, 0.0f, qQNaN(), qQNaN(), qQNaN(), qQNaN(), qQNaN(),
        qQNaN(), qQNaN(), qQNaN(), qQNaN(), qQNaN());
    group.handleMessage(_vehicle, nativeMsg);
    QCOMPARE(group.contactStateText(), QStringLiteral("计划未激活"));
    QCOMPARE(group.contactStateLevel(), 3);
    group._expireSurface(group._nativeStatusAt + 1500);
    QCOMPARE(group.contactStateText(), QStringLiteral("遥测中断"));
    QCOMPARE(group.contactStateLevel(), 3);

    // R3-W4 P2 & R4-W2 P2: native -> legacy fallback BEFORE tick must clean old native horiz AND preserve new legacy DP!
    if (group._clock.elapsed() < 1650) {
        QTest::qWait(1650 - static_cast<int>(group._clock.elapsed()));
    }
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2750, M22_CONTACT_STATE_APPROACH, M22_CONTACT_SUBSTATE_FEED_FINE,
        M22_SURFACE_CLASS_PLANE_LARGE, M22_SURFACE_FLAG_VALID | M22_SURFACE_FLAG_FRESH,
        0.0f, 0.0f, -50.0f, -50.0f, 0.0f, 0.0f, 0.2f, qQNaN(), 40.0f,
        qQNaN(), qQNaN(), 0.45f, 0.30f, qQNaN());
    group.handleMessage(_vehicle, nativeMsg);
    const qint64 staleNativeTs = group._clock.elapsed() - 1600;
    group._nativeStatusAt = staleNativeTs;
    group._alnHorizAt = staleNativeTs;
    group._alnDpAt = staleNativeTs;
    sendF("AlnDP", 0.5f);
    sendF("AlnCls", 1.0f);
    QVERIFY(group.surfaceValid());
    QCOMPARE(group._alnDp.rawValue().toDouble(), 0.5);
    QCOMPARE(group.surfaceAngleText(), QStringLiteral("—"));
    group._expireSurface(group._clock.elapsed());
    QVERIFY(group.surfaceValid());
    QCOMPARE(group.surfaceAngleText(), QStringLiteral("—"));

    // W4-01: telemetry timeout in Mode 30 (1500 ms boundary) must show "遥测中断" (level 3), NEVER "待命" (level 0)
    mavlink_msg_m22_contact_status_pack(
        _vehicle->id(), MAV_COMP_ID_AUTOPILOT1, &nativeMsg,
        2800, M22_CONTACT_STATE_APPROACH, M22_CONTACT_SUBSTATE_STANDBY,
        M22_SURFACE_CLASS_NONE, M22_SURFACE_FLAG_FRESH,
        0.0f, 0.0f, 0.0f, 0.0f, qQNaN(), qQNaN(), qQNaN(), qQNaN(), qQNaN(),
        qQNaN(), qQNaN(), qQNaN(), qQNaN(), qQNaN());
    group.handleMessage(_vehicle, nativeMsg);
    QCOMPARE(group.contactStateText(), QStringLiteral("待命"));
    group._expireForces(group._cntStAt + 1499);
    QCOMPARE(group.contactStateText(), QStringLiteral("待命"));
    group._expireForces(group._cntStAt + 1500);
    QCOMPARE(group.contactStateText(), QStringLiteral("遥测中断"));
    QCOMPARE(group.contactStateLevel(), 3);

    sendMode(5);
    QTRY_VERIFY_WITH_TIMEOUT(!group.contactMode(), TestTimeout::longMs());
}

UT_REGISTER_TEST(M22FactGroupTest, TestLabel::Integration, TestLabel::Vehicle)
