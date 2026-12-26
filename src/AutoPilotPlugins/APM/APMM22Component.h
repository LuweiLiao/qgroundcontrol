#pragma once

#include "VehicleComponent.h"

class APMM22Component final : public VehicleComponent
{
    Q_OBJECT
public:
    APMM22Component(Vehicle *vehicle, AutoPilotPlugin *autopilot, QObject *parent)
        : VehicleComponent(vehicle, autopilot, AutoPilotPlugin::UnknownVehicleComponent, parent) {}

    QStringList setupCompleteChangedTriggerList() const override { return {}; }
    QString name() const override { return tr("M22 倾转"); }

    QString description() const override { return tr("变姿、关节、六自由度控制、TiltPos 和 TiltContact 参数"); }
    QString iconResource() const override { return QStringLiteral("/qmlimages/TuningComponentIcon.png"); }
    bool requiresSetup() const override { return false; }
    bool setupComplete() const override { return true; }
    QUrl setupSource() const override
    {
        return QUrl(QStringLiteral("qrc:/qml/QGroundControl/AutoPilotPlugins/APM/APMM22Component.qml"));
    }
    QUrl summaryQmlSource() const override { return {}; }
};
