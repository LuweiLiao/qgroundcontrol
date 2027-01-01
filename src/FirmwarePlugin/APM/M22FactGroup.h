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
    Q_PROPERTY(Fact* cntSt READ cntSt CONSTANT)
    Q_PROPERTY(Fact* cntSub READ cntSub CONSTANT)
    Q_PROPERTY(Fact* alnCls READ alnCls CONSTANT)
    Q_PROPERTY(Fact* alnDp READ alnDp CONSTANT)
    Q_PROPERTY(Fact* alnDy READ alnDy CONSTANT)
    Q_PROPERTY(Fact* alnSig READ alnSig CONSTANT)
    Q_PROPERTY(Fact* alnRp READ alnRp CONSTANT)
    Q_PROPERTY(Fact* alnAng READ alnAng CONSTANT)
    Q_PROPERTY(Fact* alnK1 READ alnK1 CONSTANT)
    Q_PROPERTY(Fact* alnK2 READ alnK2 CONSTANT)
    Q_PROPERTY(Fact* alnDpl READ alnDpl CONSTANT)
    Q_PROPERTY(Fact* alnLat READ alnLat CONSTANT)
    Q_PROPERTY(bool contactMode READ contactMode NOTIFY stateChanged)
    Q_PROPERTY(QString contactStateText READ contactStateText NOTIFY stateChanged)
    Q_PROPERTY(int contactStateLevel READ contactStateLevel NOTIFY stateChanged)
    Q_PROPERTY(bool surfaceFresh READ surfaceFresh NOTIFY stateChanged)
    Q_PROPERTY(bool surfaceValid READ surfaceValid NOTIFY stateChanged)
    Q_PROPERTY(bool surfaceAligned READ surfaceAligned NOTIFY stateChanged)
    Q_PROPERTY(int surfaceClassCode READ surfaceClassCode NOTIFY stateChanged)
    Q_PROPERTY(QString surfaceClassText READ surfaceClassText NOTIFY stateChanged)
    Q_PROPERTY(int surfaceSeverity READ surfaceSeverity NOTIFY stateChanged)
    Q_PROPERTY(QString curvatureText READ curvatureText NOTIFY stateChanged)
    Q_PROPERTY(QString curvatureRadiusText READ curvatureRadiusText NOTIFY stateChanged)
    Q_PROPERTY(double surfaceHorizAngle READ surfaceHorizAngle NOTIFY stateChanged)
    Q_PROPERTY(QString surfaceAngleText READ surfaceAngleText NOTIFY stateChanged)
    Q_PROPERTY(QString alignDeltaText READ alignDeltaText NOTIFY stateChanged)
    Q_PROPERTY(QString distanceText READ distanceText NOTIFY stateChanged)
    Q_PROPERTY(bool nativeContactProtocol READ nativeContactProtocol NOTIFY stateChanged)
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
    Fact* cntSt() { return &_cntSt; }
    Fact* cntSub() { return &_cntSub; }
    Fact* alnCls() { return &_alnCls; }
    Fact* alnDp() { return &_alnDp; }
    Fact* alnDy() { return &_alnDy; }
    Fact* alnSig() { return &_alnSig; }
    Fact* alnRp() { return &_alnRp; }
    Fact* alnAng() { return &_alnAng; }
    Fact* alnK1() { return &_alnK1; }
    Fact* alnK2() { return &_alnK2; }
    Fact* alnDpl() { return &_alnDpl; }
    Fact* alnLat() { return &_alnLat; }

    bool contactMode() const;
    QString contactStateText() const;
    int contactStateLevel() const;
    bool surfaceFresh() const;
    bool surfaceValid() const;
    bool surfaceAligned() const;
    int surfaceClassCode() const;
    QString surfaceClassText() const;
    int surfaceSeverity() const;
    QString curvatureText() const;
    QString curvatureRadiusText() const;
    double surfaceHorizAngle() const;
    QString surfaceAngleText() const;
    QString alignDeltaText() const;
    QString distanceText() const;
    bool nativeContactProtocol() const { return _freshWithin(_nativeStatusAt, 1500); }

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
    void _expireSurface(qint64 now);
    void _clearNativeOnFallback(qint64 now);
    bool _freshWithin(qint64 time, qint64 limitMs) const;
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
    Fact _cntSt{0, QStringLiteral("cntSt"), FactMetaData::valueTypeDouble};
    Fact _cntSub{0, QStringLiteral("cntSub"), FactMetaData::valueTypeDouble};
    Fact _alnCls{0, QStringLiteral("alnCls"), FactMetaData::valueTypeDouble};
    Fact _alnDp{0, QStringLiteral("alnDp"), FactMetaData::valueTypeDouble};
    Fact _alnDy{0, QStringLiteral("alnDy"), FactMetaData::valueTypeDouble};
    Fact _alnSig{0, QStringLiteral("alnSig"), FactMetaData::valueTypeDouble};
    Fact _alnRp{0, QStringLiteral("alnRp"), FactMetaData::valueTypeDouble};
    Fact _alnAng{0, QStringLiteral("alnAng"), FactMetaData::valueTypeDouble};
    Fact _alnK1{0, QStringLiteral("alnK1"), FactMetaData::valueTypeDouble};
    Fact _alnK2{0, QStringLiteral("alnK2"), FactMetaData::valueTypeDouble};
    Fact _alnDpl{0, QStringLiteral("alnDpl"), FactMetaData::valueTypeDouble};
    Fact _alnLat{0, QStringLiteral("alnLat"), FactMetaData::valueTypeDouble};
    QElapsedTimer _clock;
    QTimer _timer;
    qint64 _offAt = -1, _trueAt = -1, _rtzAt = -1, _rcAt = -1;
    qint64 _forceAt = -1, _rawAt = -1, _fdesAt = -1;
    qint64 _cntStAt = -1, _cntSubAt = -1, _nativeStatusAt = -1;
    qint64 _alnClsAt = -1, _alnDpAt = -1, _alnDyAt = -1, _alnSigAt = -1, _alnRpAt = -1;
    qint64 _alnAngAt = -1, _alnHorizAt = -1, _alnK1At = -1, _alnK2At = -1, _alnDplAt = -1, _alnLatAt = -1;
    double _alnHorizDeg = qQNaN();
    bool _alnValid = false;
    int _lastAlnCls = -1;
    bool _contactSeenInMode = false;
    bool _contactSubSeenInMode = false;
    bool _contactPlanInactive = false;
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
