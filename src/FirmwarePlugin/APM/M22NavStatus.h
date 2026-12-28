#pragma once

#include <QtCore/QObject>
#include <QtCore/QStringList>
#include <QtQmlIntegration/QtQmlIntegration>

#include "MAVLinkLib.h"

class M22FactGroup;
class Vehicle;

class M22NavStatus final : public QObject
{
    Q_OBJECT
    QML_ANONYMOUS
    friend class M22FactGroupTest;

    Q_PROPERTY(bool supported READ supported NOTIFY changed)
    Q_PROPERTY(bool linkLost READ linkLost NOTIFY changed)
    Q_PROPERTY(bool rkOnline READ rkOnline NOTIFY changed)
    Q_PROPERTY(bool statusFresh READ statusFresh NOTIFY changed)
    Q_PROPERTY(bool statusDelayed READ statusDelayed NOTIFY changed)
    Q_PROPERTY(int mode READ mode NOTIFY changed)
    Q_PROPERTY(QString modeText READ modeText NOTIFY changed)
    Q_PROPERTY(QString shortModeLabel READ shortModeLabel NOTIFY changed)
    Q_PROPERTY(int severityLevel READ severityLevel NOTIFY changed)

    // RKSysSt bitmask decoded flags
    Q_PROPERTY(bool leftOnline READ leftOnline NOTIFY changed)
    Q_PROPERTY(bool rightOnline READ rightOnline NOTIFY changed)
    Q_PROPERTY(bool ptpLocked READ ptpLocked NOTIFY changed)
    Q_PROPERTY(bool leftPtpOk READ leftPtpOk NOTIFY changed)
    Q_PROPERTY(bool rightPtpOk READ rightPtpOk NOTIFY changed)
    Q_PROPERTY(bool leftImuOk READ leftImuOk NOTIFY changed)
    Q_PROPERTY(bool rightImuOk READ rightImuOk NOTIFY changed)
    Q_PROPERTY(bool ptpDaemonRunning READ ptpDaemonRunning NOTIFY changed)
    Q_PROPERTY(bool still READ still NOTIFY changed)
    Q_PROPERTY(bool calFileValid READ calFileValid NOTIFY changed)
    Q_PROPERTY(bool calLoaded READ calLoaded NOTIFY changed)
    Q_PROPERTY(bool fcuSeen READ fcuSeen NOTIFY changed)
    Q_PROPERTY(bool lioInited READ lioInited NOTIFY changed)
    Q_PROPERTY(bool lidarUpdateFresh READ lidarUpdateFresh NOTIFY changed)
    Q_PROPERTY(bool txActive READ txActive NOTIFY changed)
    Q_PROPERTY(bool degraded READ degraded NOTIFY changed)
    Q_PROPERTY(bool originConfirmed READ originConfirmed NOTIFY changed)
    Q_PROPERTY(bool calInterlockConfirmed READ calInterlockConfirmed NOTIFY changed)
    Q_PROPERTY(bool fault READ fault NOTIFY changed)
    Q_PROPERTY(bool timeAnomaly READ timeAnomaly NOTIFY changed)
    Q_PROPERTY(bool storageFault READ storageFault NOTIFY changed)

    // RK3588S / Dual-LiDAR / FAST-LIO2 numeric telemetry
    Q_PROPERTY(double rkTempC READ rkTempC NOTIFY changed)
    Q_PROPERTY(double rkCpuPct READ rkCpuPct NOTIFY changed)
    Q_PROPERTY(double rkDiskGb READ rkDiskGb NOTIFY changed)
    Q_PROPERTY(int calVersion READ calVersion NOTIFY changed)
    Q_PROPERTY(double leftPps READ leftPps NOTIFY changed)
    Q_PROPERTY(double rightPps READ rightPps NOTIFY changed)
    Q_PROPERTY(double syncUs READ syncUs NOTIFY changed)
    Q_PROPERTY(int drop5s READ drop5s NOTIFY changed)
    Q_PROPERTY(double lioHz READ lioHz NOTIFY changed)
    Q_PROPERTY(double lioTxHz READ lioTxHz NOTIFY changed)
    Q_PROPERTY(int lioFeat READ lioFeat NOTIFY changed)
    Q_PROPERTY(double lioResMm READ lioResMm NOTIFY changed)
    Q_PROPERTY(int lioAgeMs READ lioAgeMs NOTIFY changed)
    Q_PROPERTY(double lioDelayMs READ lioDelayMs NOTIFY changed)
    Q_PROPERTY(int lioResetCount READ lioResetCount NOTIFY changed)
    Q_PROPERTY(int lioFaultCode READ lioFaultCode NOTIFY changed)
    Q_PROPERTY(QString lioFaultText READ lioFaultText NOTIFY changed)

    // FCU real active EKF3 source telemetry (M22EkfSrc from compid=1)
    Q_PROPERTY(bool ekfSrcFresh READ ekfSrcFresh NOTIFY changed)
    Q_PROPERTY(int ekfActiveSet READ ekfActiveSet NOTIFY changed)
    Q_PROPERTY(int ekfPrimaryCore READ ekfPrimaryCore NOTIFY changed)
    Q_PROPERTY(QString ekfPosXyText READ ekfPosXyText NOTIFY changed)
    Q_PROPERTY(QString ekfVelXyText READ ekfVelXyText NOTIFY changed)
    Q_PROPERTY(QString ekfPosZText READ ekfPosZText NOTIFY changed)
    Q_PROPERTY(QString ekfVelZText READ ekfVelZText NOTIFY changed)
    Q_PROPERTY(QString ekfYawText READ ekfYawText NOTIFY changed)
    Q_PROPERTY(bool ekfPosXyFused READ ekfPosXyFused NOTIFY changed)
    Q_PROPERTY(bool ekfVelXyFused READ ekfVelXyFused NOTIFY changed)
    Q_PROPERTY(bool ekfPosZFused READ ekfPosZFused NOTIFY changed)
    Q_PROPERTY(bool ekfVelZFused READ ekfVelZFused NOTIFY changed)
    Q_PROPERTY(bool ekfYawFused READ ekfYawFused NOTIFY changed)
    Q_PROPERTY(bool ekfOriginValid READ ekfOriginValid NOTIFY changed)
    Q_PROPERTY(bool ekfHeightFallback READ ekfHeightFallback NOTIFY changed)
    Q_PROPERTY(bool ekfCoreMismatch READ ekfCoreMismatch NOTIFY changed)
    Q_PROPERTY(bool fcuCalInterlock READ fcuCalInterlock NOTIFY changed)
    Q_PROPERTY(QString src1ConfigText READ src1ConfigText NOTIFY changed)
    Q_PROPERTY(QString src2ConfigText READ src2ConfigText NOTIFY changed)
    Q_PROPERTY(QString src3ConfigText READ src3ConfigText NOTIFY changed)

    Q_PROPERTY(QStringList recentEvents READ recentEvents NOTIFY eventsChanged)

public:
    static constexpr int companionCompId = MAV_COMP_ID_ONBOARD_COMPUTER;

    enum Mode
    {
        ModeBoot = 0,
        ModeWait = 1,
        ModeInit = 2,
        ModeLio = 3,
        ModeCal = 4,
        ModeSwitch = 5,
        ModeFault = 6,
        ModeMaint = 7
    };

    // Severity level for toolbar badge styling
    enum Severity
    {
        SevOffline = 0,
        SevOk = 1,
        SevInit = 2,
        SevCal = 3,
        SevDegraded = 4,
        SevFault = 5
    };

    explicit M22NavStatus(M22FactGroup& group);

    void setSupported(bool enabled);
    void handleCompanionHeartbeat(qint64 now);
    void handleCompanionTelemetry(const QByteArray& key, float value, quint32 bootMs, qint64 now);
    void handleFcuEkfSrc(float value, quint32 bootMs, qint64 now);
    void tick(qint64 now);

    bool supported() const { return _supported; }
    bool linkLost() const;
    bool rkOnline() const;
    bool statusFresh() const;
    bool statusDelayed() const;
    int mode() const { return statusFresh() ? ((_sysSt >> 6) & 0x7) : -1; }
    QString modeText() const;
    QString shortModeLabel() const;
    int severityLevel() const;

    bool leftOnline() const { return _bit(0); }
    bool rightOnline() const { return _bit(1); }
    bool ptpLocked() const { return _bit(2); }
    bool still() const { return _bit(3); }
    bool calFileValid() const { return _bit(4); }
    bool fcuSeen() const { return _bit(5); }
    bool leftPtpOk() const { return _bit(9); }
    bool rightPtpOk() const { return _bit(10); }
    bool leftImuOk() const { return _bit(11); }
    bool rightImuOk() const { return _bit(12); }
    bool lioInited() const { return _bit(13); }
    bool lidarUpdateFresh() const { return _bit(14); }
    bool txActive() const { return _bit(15); }
    bool degraded() const { return _bit(16); }
    bool originConfirmed() const { return _bit(17); }
    bool calLoaded() const { return _bit(18); }
    bool calInterlockConfirmed() const { return _bit(19) || fcuCalInterlock(); }
    bool fault() const { return _bit(20); }
    bool timeAnomaly() const { return _bit(21); }
    bool storageFault() const { return _bit(22); }
    bool ptpDaemonRunning() const { return _bit(23); }

    double rkTempC() const { return _metric(_rkTemp, _rkTempAt, 6500); }
    double rkCpuPct() const { return _metric(_rkCpu, _rkCpuAt, 8500); }
    double rkDiskGb() const { return _metric(_rkDisk, _rkDiskAt, 8500); }
    int calVersion() const { return _fresh(_calVerAt, 10000) ? _calVer : 0; }
    double leftPps() const { return _metric(_leftPps, _leftPpsAt, 8500); }
    double rightPps() const { return _metric(_rightPps, _rightPpsAt, 8500); }
    double syncUs() const { return (ptpLocked() && _fresh(_syncAt, 4500) && _syncUs >= 0) ? _syncUs : qQNaN(); }
    int drop5s() const { return _fresh(_dropAt, 8500) ? _drop5s : -1; }
    double lioHz() const { return _metric(_lioHz, _lioHzAt, 6500); }
    double lioTxHz() const { return _metric(_lioTxHz, _lioTxHzAt, 8500); }
    int lioFeat() const { return _fresh(_lioFeatAt, 8500) ? _lioFeat : -1; }
    double lioResMm() const { return _metric(_lioResMm, _lioResAt, 8500); }
    int lioAgeMs() const { return _fresh(_lioAgeAt, 8500) ? _lioAgeMs : -1; }
    double lioDelayMs() const { return _metric(_lioDelayMs, _lioDelayAt, 8500); }
    int lioResetCount() const { return _fresh(_lioRstAt, 8500) ? _lioRst : -1; }
    int lioFaultCode() const { return _fresh(_lioFaultAt, 8500) ? _lioFault : 0; }
    QString lioFaultText() const;

    bool ekfSrcFresh() const;
    int ekfActiveSet() const { return ekfSrcFresh() ? static_cast<int>(_ekfMask & 0x3U) : 0; }
    int ekfPrimaryCore() const { return ekfSrcFresh() ? static_cast<int>((_ekfMask >> 20) & 0x7U) : -1; }
    QString ekfPosXyText() const;
    QString ekfVelXyText() const;
    QString ekfPosZText() const;
    QString ekfVelZText() const;
    QString ekfYawText() const;
    bool ekfPosXyFused() const { return ekfSrcFresh() && ((_ekfMask & (1U << 12)) != 0); }
    bool ekfVelXyFused() const { return ekfSrcFresh() && ((_ekfMask & (1U << 13)) != 0); }
    bool ekfPosZFused() const { return ekfSrcFresh() && ((_ekfMask & (1U << 14)) != 0); }
    bool ekfVelZFused() const { return ekfSrcFresh() && ((_ekfMask & (1U << 15)) != 0); }
    bool ekfYawFused() const { return ekfSrcFresh() && ((_ekfMask & (1U << 16)) != 0); }
    bool ekfOriginValid() const { return ekfSrcFresh() && ((_ekfMask & (1U << 17)) != 0); }
    bool ekfHeightFallback() const { return ekfSrcFresh() && ((_ekfMask & (1U << 18)) != 0); }
    bool ekfCoreMismatch() const { return ekfSrcFresh() && ((_ekfMask & (1U << 19)) != 0); }
    bool fcuCalInterlock() const { return ekfSrcFresh() && ((_ekfMask & (1U << 23)) != 0); }
    QString src1ConfigText() const;
    QString src2ConfigText() const;
    QString src3ConfigText() const;

    QStringList recentEvents() const { return _events; }

    Q_INVOKABLE void requestRefresh(bool detail = true);

signals:
    void changed();
    void eventsChanged();

private:
    bool _bit(int b) const { return statusFresh() && ((_sysSt & (1U << b)) != 0); }
    bool _fresh(qint64 at, qint64 maxAgeMs) const;
    double _metric(double val, qint64 at, qint64 maxAgeMs) const;
    void _maybeEmitLateJoinSummary();
    void _appendEvent(const QString& text);
    QString _configSummaryForSet(int setNum) const;

    M22FactGroup& _group;
    Vehicle* const _vehicle;
    bool _supported = false;
    bool _summaryEmitted = false;

    qint64 _hbAt = -1;
    qint64 _sysStAt = -1;
    quint32 _sysStBootMs = 0;
    quint32 _sysSt = 0;

    qint64 _rkTempAt = -1, _rkCpuAt = -1, _rkDiskAt = -1, _calVerAt = -1;
    qint64 _leftPpsAt = -1, _rightPpsAt = -1, _syncAt = -1, _dropAt = -1;
    qint64 _lioHzAt = -1, _lioTxHzAt = -1, _lioFeatAt = -1, _lioResAt = -1;
    qint64 _lioAgeAt = -1, _lioDelayAt = -1, _lioRstAt = -1, _lioFaultAt = -1;

    double _rkTemp = qQNaN();
    double _rkCpu = qQNaN();
    double _rkDisk = qQNaN();
    int _calVer = 0;
    double _leftPps = qQNaN();
    double _rightPps = qQNaN();
    double _syncUs = qQNaN();
    int _drop5s = -1;
    double _lioHz = qQNaN();
    double _lioTxHz = qQNaN();
    int _lioFeat = -1;
    double _lioResMm = qQNaN();
    int _lioAgeMs = -1;
    double _lioDelayMs = qQNaN();
    int _lioRst = -1;
    int _lioFault = 0;

    qint64 _ekfSrcAt = -1;
    quint32 _ekfSrcBootMs = 0;
    quint32 _ekfMask = 0;

    QStringList _events;
};
