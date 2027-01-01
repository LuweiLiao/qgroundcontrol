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
    void _forceCalibrationSupport();
    void _forceCalibrationSequence();
    void _forceCalibrationGuards();
    void _lidarCalibrationSupport();
    void _lidarCalibrationSequence();
    void _lidarCalibrationGuards();
    void _navStatusTelemetryAndSummary();
    void _lidarCalibrationHardening();
    void _lio2ParameterLabels();
    void _statusTextLocalizationAndNavEvents();
    void _contactStateAndSurfaceCurvature();
};
