#pragma once

#include <QtCore/QObject>
#include <QtCore/QStringList>
#include <QtQmlIntegration/QtQmlIntegration>

#include "MAVLinkLib.h"

class M22FactGroup;
class Vehicle;

class M22LidarCalibration final : public QObject
{
    Q_OBJECT
    QML_ANONYMOUS
    friend class M22FactGroupTest;
    Q_PROPERTY(bool supported READ supported NOTIFY changed)
    Q_PROPERTY(bool online READ online NOTIFY changed)
    Q_PROPERTY(int state READ state NOTIFY changed)
    Q_PROPERTY(int outcome READ outcome NOTIFY changed)
    Q_PROPERTY(bool busy READ busy NOTIFY changed)
    Q_PROPERTY(bool stale READ stale NOTIFY changed)
    Q_PROPERTY(bool interlockActive READ interlockActive NOTIFY changed)
    Q_PROPERTY(bool switching READ switching NOTIFY changed)
    Q_PROPERTY(bool restoring READ restoring NOTIFY changed)
    Q_PROPERTY(bool pending READ pending NOTIFY changed)
    Q_PROPERTY(bool canStart READ canStart NOTIFY changed)
    Q_PROPERTY(bool canConfirm READ canConfirm NOTIFY changed)
    Q_PROPERTY(bool canCancel READ canCancel NOTIFY changed)
    Q_PROPERTY(double progress READ progress NOTIFY changed)
    Q_PROPERTY(int readyMask READ readyMask NOTIFY changed)
    Q_PROPERTY(bool leftOnline READ leftOnline NOTIFY changed)
    Q_PROPERTY(bool rightOnline READ rightOnline NOTIFY changed)
    Q_PROPERTY(bool ptpLocked READ ptpLocked NOTIFY changed)
    Q_PROPERTY(bool still READ still NOTIFY changed)
    Q_PROPERTY(bool calibratedActive READ calibratedActive NOTIFY changed)
    Q_PROPERTY(bool fcuSeen READ fcuSeen NOTIFY changed)
    Q_PROPERTY(double pitch READ pitch NOTIFY changed)
    Q_PROPERTY(double roll READ roll NOTIFY changed)
    Q_PROPERTY(double syncUs READ syncUs NOTIFY changed)
    Q_PROPERTY(bool resultsReady READ resultsReady NOTIFY changed)
    Q_PROPERTY(double medBefore READ medBefore NOTIFY changed)
    Q_PROPERTY(double medAfter READ medAfter NOTIFY changed)
    Q_PROPERTY(double sideBefore READ sideBefore NOTIFY changed)
    Q_PROPERTY(double sideAfter READ sideAfter NOTIFY changed)
    Q_PROPERTY(double rotDeg READ rotDeg NOTIFY changed)
    Q_PROPERTY(double transMm READ transMm NOTIFY changed)
    Q_PROPERTY(double gravDeg READ gravDeg NOTIFY changed)
    Q_PROPERTY(QString notice READ notice NOTIFY changed)
    Q_PROPERTY(QStringList messages READ messages NOTIFY messagesChanged)

public:
    static constexpr int companionCompId = MAV_COMP_ID_ONBOARD_COMPUTER;

    explicit M22LidarCalibration(M22FactGroup& group);
    void setSupported(bool enabled);
    void handleTelemetry(const QByteArray& key, float value, quint32 bootMs);
    void tick(qint64 now);

    bool supported() const { return _supported; }

    bool online() const;

    int state() const { return _state; }

    int outcome() const { return _outcome; }

    bool pending() const { return _pending != None; }

    bool switching() const { return _state == Switching; }

    bool restoring() const { return _state == Restoring; }

    bool busy() const { return pending() || _switching() || _waiting() || _sampling() || _solving(); }

    bool interlockActive() const;

    bool stale() const;
    bool canStart() const;
    bool canConfirm() const;
    bool canCancel() const;
    double progress() const;

    int readyMask() const;

    bool leftOnline() const { return (readyMask() & BitLeft) != 0; }

    bool rightOnline() const { return (readyMask() & BitRight) != 0; }

    bool ptpLocked() const { return (readyMask() & BitPtp) != 0; }

    bool still() const { return (readyMask() & BitStill) != 0; }

    bool calibratedActive() const { return (readyMask() & BitCalActive) != 0; }

    bool fcuSeen() const { return (readyMask() & BitFcu) != 0; }

    double pitch() const;
    double roll() const;
    double syncUs() const;

    bool resultsReady() const
    {
        return !busy() && (_outcome == Success || _outcome == Failed || calibratedActive()) &&
               _resultMask == AllResultsMask;
    }

    double medBefore() const { return _medBefore; }

    double medAfter() const { return _medAfter; }

    double sideBefore() const { return _sideBefore; }

    double sideAfter() const { return _sideAfter; }

    double rotDeg() const { return _rotDeg; }

    double transMm() const { return _transMm; }

    double gravDeg() const { return _gravDeg; }

    QString notice() const;

    QStringList messages() const { return _messages; }

    Q_INVOKABLE void start();
    Q_INVOKABLE void confirm(int pose);
    Q_INVOKABLE void cancel();
    Q_INVOKABLE void refresh();

signals:
    void changed();
    void messagesChanged();

private:
    enum Action
    {
        None = 0,
        Start = 1,
        Confirm = 2,
        Cancel = 3,
        Refresh = 4
    };

    enum State
    {
        Idle = 0,
        WaitPose1 = 1,
        WaitPose2 = 2,
        WaitPose3 = 3,
        WaitPose4 = 4,
        Switching = 5,
        Restoring = 6,
        SamplePose1 = 11,
        SamplePose2 = 12,
        SamplePose3 = 13,
        SamplePose4 = 14,
        Solving = 19,
        Success = 20,
        Failed = 21
    };

    enum ReadyBit
    {
        BitLeft = 1 << 0,
        BitRight = 1 << 1,
        BitPtp = 1 << 2,
        BitStill = 1 << 3,
        BitCalActive = 1 << 4,
        BitFcu = 1 << 5
    };

    static constexpr int AllResultsMask = 0x7F;

    bool _switching() const { return _state == Switching || _state == Restoring; }

    bool _waiting() const { return _state >= WaitPose1 && _state <= WaitPose4; }

    bool _sampling() const { return _state >= SamplePose1 && _state <= SamplePose4; }

    bool _solving() const { return _state == Solving; }

    bool _connected() const;
    QString _blockReason(bool requireStill) const;
    void _clearResults();
    void _send(Action action, int pose = 0);
    void _commandResult(int id, int component, int command, int result, int failure);
    void _append(const QString& text);

    M22FactGroup& _group;
    Vehicle* const _vehicle;
    bool _supported = false;
    State _state = Idle;
    State _outcome = Idle;
    Action _pending = None;
    qint64 _sentAt = -1;
    qint64 _telemetryAt = -1;
    qint64 _stateAt = -1;
    qint64 _progressAt = -1;
    qint64 _readyAt = -1;
    qint64 _pitchAt = -1;
    qint64 _rollAt = -1;
    qint64 _syncAt = -1;
    quint32 _stateBootMs = 0;
    quint32 _progressBootMs = 0;
    quint32 _readyBootMs = 0;
    double _progress = 0;
    int _readyMask = 0;
    double _pitch = qQNaN();
    double _roll = qQNaN();
    double _syncUs = qQNaN();
    int _resultMask = 0;
    double _medBefore = qQNaN();
    double _medAfter = qQNaN();
    double _sideBefore = qQNaN();
    double _sideAfter = qQNaN();
    double _rotDeg = qQNaN();
    double _transMm = qQNaN();
    double _gravDeg = qQNaN();
    QString _notice;
    QStringList _messages;
};
