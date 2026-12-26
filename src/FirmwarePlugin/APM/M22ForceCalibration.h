#pragma once

#include <QtCore/QObject>
#include <QtCore/QSet>
#include <QtCore/QStringList>
#include <QtQmlIntegration/QtQmlIntegration>

#include "MAVLinkMessageType.h"

class M22FactGroup;
class Vehicle;

class M22ForceCalibration final : public QObject
{
    Q_OBJECT
    QML_ANONYMOUS
    friend class M22FactGroupTest;
    Q_PROPERTY(bool supported READ supported NOTIFY changed)
    Q_PROPERTY(int state READ state NOTIFY changed)
    Q_PROPERTY(int outcome READ outcome NOTIFY changed)
    Q_PROPERTY(bool busy READ busy NOTIFY changed)
    Q_PROPERTY(bool stale READ stale NOTIFY changed)
    Q_PROPERTY(bool pending READ pending NOTIFY changed)
    Q_PROPERTY(bool canStart READ canStart NOTIFY changed)
    Q_PROPERTY(bool canConfirm READ canConfirm NOTIFY changed)
    Q_PROPERTY(bool canCancel READ canCancel NOTIFY changed)
    Q_PROPERTY(double progress READ progress NOTIFY changed)
    Q_PROPERTY(double pitch READ pitch NOTIFY changed)
    Q_PROPERTY(QString notice READ notice NOTIFY changed)
    Q_PROPERTY(QStringList messages READ messages NOTIFY messagesChanged)
    Q_PROPERTY(bool resultsReady READ resultsReady NOTIFY changed)

public:
    explicit M22ForceCalibration(M22FactGroup& group);
    void setSupported(bool enabled);
    void handleTelemetry(const QByteArray& key, float value, quint32 bootMs);
    void handleParameter(const mavlink_message_t& message);
    void tick(qint64 now);

    bool supported() const { return _supported; }

    int state() const { return _state; }

    int outcome() const { return _outcome; }

    bool pending() const { return _pending != None; }

    bool busy() const { return pending() || _waiting() || _sampling(); }

    bool stale() const;
    bool canStart() const;
    bool canConfirm() const;
    bool canCancel() const;
    double progress() const;
    double pitch() const;
    QString notice() const;

    QStringList messages() const { return _messages; }

    bool resultsReady() const;

    Q_INVOKABLE void start();
    Q_INVOKABLE void confirm(int pose);
    Q_INVOKABLE void cancel();
    Q_INVOKABLE void refreshResults();

signals:
    void changed();
    void messagesChanged();

private:
    enum Action
    {
        None = 0,
        Start = 1,
        Confirm = 2,
        Cancel = 3
    };

    enum State
    {
        Idle = 0,
        Level = 1,
        Up = 2,
        Down = 3,
        SampleLevel = 11,
        SampleUp = 12,
        SampleDown = 13,
        Success = 20,
        Failed = 21
    };

    bool _waiting() const { return _state >= Level && _state <= Down; }

    bool _sampling() const { return _state >= SampleLevel && _state <= SampleDown; }

    bool _connected() const;
    QString _blockReason() const;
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
    qint64 _stateAt = -1;
    qint64 _progressAt = -1;
    quint32 _lastBootMs = 0;
    quint32 _progressBootMs = 0;
    double _progress = 0;
    QString _notice;
    QStringList _messages;
    QSet<QString> _readbacks;
};
