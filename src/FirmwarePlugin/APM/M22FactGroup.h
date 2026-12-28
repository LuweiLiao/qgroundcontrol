#pragma once

#include <QtCore/QElapsedTimer>

#include "FactGroup.h"
#include "M22ForceCalibration.h"
#include "M22LidarCalibration.h"
#include "M22NavStatus.h"

class M22FactGroup final : public FactGroup
{
    Q_OBJECT
    friend class M22FactGroupTest;
    friend class M22ForceCalibration;
    friend class M22LidarCalibration;
    friend class M22NavStatus;
    Q_PROPERTY(bool recognized READ recognized NOTIFY recognizedChanged)
    Q_PROPERTY(Fact* pitOff READ pitOff CONSTANT)
    Q_PROPERTY(Fact* pitTrue READ pitTrue CONSTANT)
    Q_PROPERTY(Fact* rtzCh READ rtzCh CONSTANT)
    Q_PROPERTY(Fact* forceN READ forceN CONSTANT)
    Q_PROPERTY(Fact* frcRaw READ frcRaw CONSTANT)
    Q_PROPERTY(M22ForceCalibration* forceCalibration READ forceCalibration CONSTANT)
    Q_PROPERTY(M22LidarCalibration* lidarCalibration READ lidarCalibration CONSTANT)
    Q_PROPERTY(M22NavStatus* navStatus READ navStatus CONSTANT)
    Q_PROPERTY(Fact* cntFdes READ cntFdes CONSTANT)
    Q_PROPERTY(bool contactMode READ contactMode NOTIFY stateChanged)
    Q_PROPERTY(int pitchChannel READ pitchChannel NOTIFY stateChanged)
    Q_PROPERTY(int returnChannel READ returnChannel NOTIFY stateChanged)
    Q_PROPERTY(QVariant stickCentered READ stickCentered NOTIFY stateChanged)
    Q_PROPERTY(int returnSwitchPwm READ returnSwitchPwm NOTIFY stateChanged)
    Q_PROPERTY(double maxAngle READ maxAngle NOTIFY stateChanged)
    Q_PROPERTY(double maxRate READ maxRate NOTIFY stateChanged)
    Q_PROPERTY(QString inhibit READ inhibit NOTIFY stateChanged)
    Q_PROPERTY(QString progress READ progress NOTIFY stateChanged)
    Q_PROPERTY(bool announce MEMBER _announce NOTIFY announceChanged)

public:
    static constexpr int tiltPosMode = 29;
    static constexpr int tiltContactMode = 30;

    explicit M22FactGroup(Vehicle* vehicle);
    void initialize();
    bool matchesFrame() const;

    bool recognized() const { return _recognized; }

    Fact* pitOff() { return &_pitOff; }

    Fact* pitTrue() { return &_pitTrue; }

    Fact* rtzCh() { return &_rtzCh; }

    Fact* forceN() { return &_forceN; }

    Fact* frcRaw() { return &_frcRaw; }

    M22ForceCalibration* forceCalibration() { return &_calibration; }

    M22LidarCalibration* lidarCalibration() { return &_lidarCalibration; }

    M22NavStatus* navStatus() { return &_navStatus; }

    Fact* cntFdes() { return &_cntFdes; }

    bool contactMode() const;

    int pitchChannel() const { return _pitchChannel; }

    int returnChannel() const { return _returnChannel; }

    QVariant stickCentered() const;
    int returnSwitchPwm() const;
    double maxAngle() const;
    double maxRate() const;
    QString inhibit() const;

    QString progress() const { return _progress; }

    Q_INVOKABLE void requestTilt(double angle, double rate);
    void handleMessage(Vehicle* vehicle, const mavlink_message_t& message) final;

signals:
    void recognizedChanged();
    void stateChanged();
    void announceChanged();

private:
    void _parametersReady(bool ready);
    void _tick();
    void _expireForces(qint64 now);
    int _radioPwm(int channel) const;
    QString _controlBlock() const;
    double _parameter(const QString& key) const;
    void _finish(const QString& text);
    bool _fresh(qint64 time) const;

    Vehicle* _vehicle;
    Fact _pitOff{0, QStringLiteral("pitOff"), FactMetaData::valueTypeDouble};
    Fact _pitTrue{0, QStringLiteral("pitTrue"), FactMetaData::valueTypeDouble};
    Fact _rtzCh{0, QStringLiteral("rtzCh"), FactMetaData::valueTypeDouble};
    Fact _forceN{0, QStringLiteral("forceN"), FactMetaData::valueTypeDouble};
    Fact _frcRaw{0, QStringLiteral("frcRaw"), FactMetaData::valueTypeDouble};
    Fact _cntFdes{0, QStringLiteral("cntFdes"), FactMetaData::valueTypeDouble};
    QElapsedTimer _clock;
    QTimer _timer;
    qint64 _offAt = -1, _trueAt = -1, _rtzAt = -1, _rcAt = -1;
    qint64 _forceAt = -1, _rawAt = -1, _fdesAt = -1;
    qint64 _lastReport = -3000, _deadline = 0, _settledAt = -1;
    bool _recognized = false;
    bool _announce = true;
    bool _tilting = false;
    bool _waitingAck = false;
    bool _tracking = false;
    double _target = 0;
    QString _progress;
    QVector<int> _channels;
    int _pitchChannel = 0;
    int _returnChannel = 0;
    M22ForceCalibration _calibration{*this};
    M22LidarCalibration _lidarCalibration{*this};
    M22NavStatus _navStatus{*this};
};
