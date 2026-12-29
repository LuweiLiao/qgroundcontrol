#pragma once

#include "M22LidarPointGeometry.h"

#include <QtCore/QElapsedTimer>
#include <QtCore/QHash>
#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtCore/QTimer>
#include <QtCore/QVector>
#include <QtGui/QQuaternion>
#include <QtGui/QVector3D>
#include <QtNetwork/QHostAddress>
#include <QtNetwork/QUdpSocket>
#include <QtQmlIntegration/QtQmlIntegration>

#include <cstdint>

class M22LidarStreamController : public QObject
{
    Q_OBJECT
    QML_ELEMENT

    Q_PROPERTY(bool active READ active WRITE setActive NOTIFY activeChanged)
    Q_PROPERTY(bool fineQuality READ fineQuality WRITE setFineQuality NOTIFY fineQualityChanged)
    Q_PROPERTY(bool hideCeiling READ hideCeiling WRITE setHideCeiling NOTIFY hideCeilingChanged)
    Q_PROPERTY(bool showMap READ showMap WRITE setShowMap NOTIFY showMapChanged)
    Q_PROPERTY(bool showScan READ showScan WRITE setShowScan NOTIFY showScanChanged)
    Q_PROPERTY(QString hostOverride READ hostOverride WRITE setHostOverride NOTIFY hostOverrideChanged)
    Q_PROPERTY(int port READ port WRITE setPort NOTIFY portChanged)

    Q_PROPERTY(bool online READ online NOTIFY statsChanged)
    Q_PROPERTY(QString connectedHost READ connectedHost NOTIFY statsChanged)
    Q_PROPERTY(int mapPointCount READ mapPointCount NOTIFY statsChanged)
    Q_PROPERTY(int scanPointCount READ scanPointCount NOTIFY statsChanged)
    Q_PROPERTY(int trajPointCount READ trajPointCount NOTIFY statsChanged)
    Q_PROPERTY(int totalRemoteVoxels READ totalRemoteVoxels NOTIFY statsChanged)
    Q_PROPERTY(double rxKbps READ rxKbps NOTIFY statsChanged)
    Q_PROPERTY(double minRangeM READ minRangeM NOTIFY statsChanged)
    Q_PROPERTY(bool vehicleArmed READ vehicleArmed NOTIFY statsChanged)

    Q_PROPERTY(QVector3D vehiclePos READ vehiclePos NOTIFY poseChanged)
    Q_PROPERTY(QQuaternion vehicleQuat READ vehicleQuat NOTIFY poseChanged)
    Q_PROPERTY(bool hasPose READ hasPose NOTIFY poseChanged)

    Q_PROPERTY(M22LidarPointGeometry *mapGeometry READ mapGeometry CONSTANT)
    Q_PROPERTY(M22LidarPointGeometry *scanGeometry READ scanGeometry CONSTANT)
    Q_PROPERTY(M22LidarPointGeometry *trajGeometry READ trajGeometry CONSTANT)

public:
    explicit M22LidarStreamController(QObject *parent = nullptr);
    ~M22LidarStreamController() override;

    bool active() const { return _active; }
    void setActive(bool active);

    bool fineQuality() const { return _fineQuality; }
    void setFineQuality(bool fine);

    bool hideCeiling() const { return _hideCeiling; }
    void setHideCeiling(bool hide);

    bool showMap() const { return _showMap; }
    void setShowMap(bool show);

    bool showScan() const { return _showScan; }
    void setShowScan(bool show);

    QString hostOverride() const { return _hostOverride; }
    void setHostOverride(const QString &host);

    int port() const { return _port; }
    void setPort(int port);

    bool online() const { return _online; }
    QString connectedHost() const { return _connectedHost; }
    int mapPointCount() const { return _mapPts.size(); }
    int scanPointCount() const { return _liveScan.size(); }
    int trajPointCount() const { return _trajPts.size(); }
    int totalRemoteVoxels() const { return static_cast<int>(_totalRemoteVox); }
    double rxKbps() const { return _rxKbps; }
    double minRangeM() const { return _minRangeM; }
    bool vehicleArmed() const { return _vehicleArmed; }

    QVector3D vehiclePos() const { return _vehiclePos; }
    QQuaternion vehicleQuat() const { return _vehicleQuat; }
    bool hasPose() const { return _hasPose; }

    M22LidarPointGeometry *mapGeometry() { return &_mapGeo; }
    M22LidarPointGeometry *scanGeometry() { return &_scanGeo; }
    M22LidarPointGeometry *trajGeometry() { return &_trajGeo; }

    Q_INVOKABLE void clearMap();
    Q_INVOKABLE void resyncMap();
    Q_INVOKABLE void refreshGeometries();

signals:
    void activeChanged();
    void fineQualityChanged();
    void hideCeilingChanged();
    void showMapChanged();
    void showScanChanged();
    void hostOverrideChanged();
    void portChanged();
    void statsChanged();
    void poseChanged();

private slots:
    void _onReadyRead();
    void _onHeartbeatTick();
    void _onFlushTick();

private:
    void _sendSubPacket(uint8_t cmd, uint8_t flags = 0);
    void _sendSubTo(const QHostAddress &addr, uint8_t cmd, uint8_t flags);
    void _resetLocalData(bool clearTraj);
    void _flushMapGeometry();
    void _flushScanGeometry();
    void _flushTrajGeometry();

    QUdpSocket _sock;
    QTimer _hbTimer;
    QTimer _flushTimer;
    QElapsedTimer _clock;

    bool _active = false;
    bool _fineQuality = false;
    bool _hideCeiling = false;
    bool _showMap = true;
    bool _showScan = true;
    QString _hostOverride;
    int _port = 14595;

    QHostAddress _lockedAddr;
    QString _connectedHost;
    bool _online = false;
    qint64 _lastRxMs = -100000;
    qint64 _lastRateMs = 0;
    qint64 _bytesWindow = 0;
    double _rxKbps = 0.0;

    uint32_t _clientEpoch = 1;
    uint32_t _remoteMapEpoch = 0;
    uint32_t _totalRemoteVox = 0;
    double _minRangeM = 20.0;
    bool _vehicleArmed = false;

    float _zLo = -0.5f;
    float _zHi = 2.5f;
    bool _hasPose = false;
    QVector3D _vehiclePos{0.0f, 0.0f, 0.0f};
    QQuaternion _vehicleQuat;

    // Accumulated 3D map in Qt3D coordinates (keyed by quantized 5 mm voxel)
    QHash<quint64, int> _mapIndex;
    QVector<QVector3D> _mapPts;
    QVector<quint64> _mapKeys;
    int _mapRingCursor = 0;

    // Double-buffered live scan
    QVector<QVector3D> _stagingScan;
    QVector<QVector3D> _liveScan;
    qint64 _lastScanStartMs = 0;

    // Trajectory polyline in Qt3D coordinates
    QVector<QVector3D> _trajPts;

    bool _mapDirty = false;
    bool _scanDirty = false;
    bool _trajDirty = false;
    qint64 _lastMapFlushMs = 0;

    M22LidarPointGeometry _mapGeo;
    M22LidarPointGeometry _scanGeo;
    M22LidarPointGeometry _trajGeo;
};
