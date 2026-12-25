#include "M22FactGroupTest.h"

#include "M22FactGroup.h"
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

UT_REGISTER_TEST(M22FactGroupTest, TestLabel::Integration, TestLabel::Vehicle)
