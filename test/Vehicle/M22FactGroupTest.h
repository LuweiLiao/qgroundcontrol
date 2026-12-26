#pragma once

#include "BaseClasses/VehicleTest.h"

class M22FactGroupTest : public VehicleTestAPM
{
    Q_OBJECT

public:
    M22FactGroupTest() { setWaitForParameters(true); }

private slots:
    void _stickAndReturnSwitch();
    void _unavailableInputs();
    void _flightModes();
    void _parameterLabels();
    void _contactForces();
};
