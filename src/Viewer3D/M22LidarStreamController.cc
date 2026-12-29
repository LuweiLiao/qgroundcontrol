#include "M22LidarStreamController.h"

#include <QtNetwork/QNetworkDatagram>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

constexpr uint32_t kStreamSubMagic  = 0x5332324Du;  // "M22S"
constexpr uint32_t kStreamDataMagic = 0x4332324Du;  // "M22C"
constexpr uint8_t  kStreamProtoVer  = 1u;
constexpr uint8_t  kPktPose         = 1u;
constexpr uint8_t  kPktMapVoxels    = 2u;
constexpr uint8_t  kPktLiveScan     = 3u;
constexpr uint8_t  kPktMapDelete    = 4u;
constexpr float    kPtQuantScaleM   = 0.005f;
constexpr int      kMaxMapPts       = 60000;
constexpr int      kMaxScanPts      = 2500;
constexpr int      kMaxTrajPts      = 1200;

#pragma pack(push, 1)
struct M22CloudSubPkt {
    uint32_t magic;
    uint8_t  version;
    uint8_t  cmd;
    uint8_t  quality;
    uint8_t  flags;
    uint32_t client_epoch;
    uint32_t reserved;
};

struct M22CloudHdr {
    uint32_t magic;
    uint8_t  version;
    uint8_t  pkt_type;
    uint16_t count;
    uint32_t seq;
    uint32_t map_epoch;
    uint32_t total_vox;
    uint16_t voxel_mm;
    uint16_t flags;
};

struct M22CloudPose {
    float px, py, pz;
    float qw, qx, qy, qz;
    float z_lo, z_hi;
    float min_range_m;
    uint32_t scan_id;
    uint32_t reserved;
};

struct M22Pt6 {
    int16_t x_q;
    int16_t y_q;
    int16_t z_q;
};
#pragma pack(pop)

static_assert(sizeof(M22CloudSubPkt) == 16, "M22CloudSubPkt must be 16 bytes");
static_assert(sizeof(M22CloudHdr) == 24, "M22CloudHdr must be 24 bytes");
static_assert(sizeof(M22CloudPose) == 48, "M22CloudPose must be 48 bytes");
static_assert(sizeof(M22Pt6) == 6, "M22Pt6 must be 6 bytes");

inline QVector3D fluToQt(float x, float y, float z)
{
    return QVector3D(-y, z, -x);
}

inline quint64 packPtKey(int16_t xq, int16_t yq, int16_t zq)
{
    const quint64 ux = static_cast<quint64>(static_cast<uint16_t>(static_cast<int32_t>(xq) + 32768));
    const quint64 uy = static_cast<quint64>(static_cast<uint16_t>(static_cast<int32_t>(yq) + 32768));
    const quint64 uz = static_cast<quint64>(static_cast<uint16_t>(static_cast<int32_t>(zq) + 32768));
    return (ux << 32) | (uy << 16) | uz;
}

inline void turboColor(float t, float &r, float &g, float &b)
{
    t = std::clamp(t, 0.0f, 1.0f);
    static constexpr float stops[5][3] = {
        {0.19f, 0.36f, 0.88f},
        {0.13f, 0.78f, 0.83f},
        {0.34f, 0.84f, 0.38f},
        {0.96f, 0.81f, 0.20f},
        {0.93f, 0.28f, 0.20f},
    };
    const float s = t * 4.0f;
    const int i = std::min(3, static_cast<int>(s));
    const float f = s - static_cast<float>(i);
    r = stops[i][0] + f * (stops[i + 1][0] - stops[i][0]);
    g = stops[i][1] + f * (stops[i + 1][1] - stops[i][1]);
    b = stops[i][2] + f * (stops[i + 1][2] - stops[i][2]);
}

}  // namespace

M22LidarStreamController::M22LidarStreamController(QObject *parent)
    : QObject(parent)
{
    _clock.start();
    _lastRateMs = _clock.elapsed();

    _mapGeo.setPrimitiveMode(QQuick3DGeometry::PrimitiveType::Points);
    _scanGeo.setPrimitiveMode(QQuick3DGeometry::PrimitiveType::Points);
    _trajGeo.setPrimitiveMode(QQuick3DGeometry::PrimitiveType::LineStrip);

    _mapPts.reserve(16384);
    _stagingScan.reserve(kMaxScanPts);
    _liveScan.reserve(kMaxScanPts);
    _trajPts.reserve(kMaxTrajPts);

    _sock.bind(QHostAddress::AnyIPv4, 0, QUdpSocket::ShareAddress);
    _sock.setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, 2 * 1024 * 1024);
    connect(&_sock, &QUdpSocket::readyRead, this, &M22LidarStreamController::_onReadyRead);

    _hbTimer.setInterval(1000);
    connect(&_hbTimer, &QTimer::timeout, this, &M22LidarStreamController::_onHeartbeatTick);

    _flushTimer.setInterval(80);
    connect(&_flushTimer, &QTimer::timeout, this, &M22LidarStreamController::_onFlushTick);
}

M22LidarStreamController::~M22LidarStreamController()
{
    if (_active) {
        _sendSubPacket(2u, 0u);
    }
}

void M22LidarStreamController::setActive(bool active)
{
    if (_active == active) {
        return;
    }
    _active = active;
    emit activeChanged();

    if (_active) {
        _lastRateMs = _clock.elapsed();
        _bytesWindow = 0;
        _hbTimer.start();
        _flushTimer.start();
        _sendSubPacket(0u, 0u);
        refreshGeometries();
    } else {
        _sendSubPacket(2u, 0u);
        _hbTimer.stop();
        _flushTimer.stop();
        _rxKbps = 0.0;
        emit statsChanged();
    }
}

void M22LidarStreamController::setFineQuality(bool fine)
{
    if (_fineQuality == fine) {
        return;
    }
    _fineQuality = fine;
    emit fineQualityChanged();
    if (_active) {
        _sendSubPacket(0u, 0u);
    }
}

void M22LidarStreamController::setHideCeiling(bool hide)
{
    if (_hideCeiling == hide) {
        return;
    }
    _hideCeiling = hide;
    emit hideCeilingChanged();
    _mapDirty = true;
    _scanDirty = true;
    if (_active) {
        _flushMapGeometry();
        _flushScanGeometry();
    }
}

void M22LidarStreamController::setShowMap(bool show)
{
    if (_showMap == show) {
        return;
    }
    _showMap = show;
    emit showMapChanged();
}

void M22LidarStreamController::setShowScan(bool show)
{
    if (_showScan == show) {
        return;
    }
    _showScan = show;
    emit showScanChanged();
}

void M22LidarStreamController::setHostOverride(const QString &host)
{
    const QString trimmed = host.trimmed();
    if (_hostOverride == trimmed) {
        return;
    }
    _hostOverride = trimmed;
    _lockedAddr.clear();
    emit hostOverrideChanged();
    if (_active) {
        _sendSubPacket(0u, 1u);
    }
}

void M22LidarStreamController::setPort(int port)
{
    if (_port == port || port <= 0 || port > 65535) {
        return;
    }
    _port = port;
    emit portChanged();
    if (_active) {
        _sendSubPacket(0u, 0u);
    }
}

void M22LidarStreamController::clearMap()
{
    ++_clientEpoch;
    _resetLocalData(true);
    if (_active) {
        _sendSubPacket(1u, 0u);
    }
    emit statsChanged();
}

void M22LidarStreamController::resyncMap()
{
    _resetLocalData(false);
    if (_active) {
        _sendSubPacket(0u, 1u);
    }
    emit statsChanged();
}

void M22LidarStreamController::refreshGeometries()
{
    _flushMapGeometry();
    _flushScanGeometry();
    _flushTrajGeometry();
    _mapDirty = false;
    _scanDirty = false;
    _trajDirty = false;
    _lastMapFlushMs = _clock.elapsed();
}

void M22LidarStreamController::_resetLocalData(bool clearTraj)
{
    _mapIndex.clear();
    _mapPts.clear();
    _mapKeys.clear();
    _mapRingCursor = 0;
    _stagingScan.clear();
    _liveScan.clear();
    _mapGeo.clearGeometry();
    _scanGeo.clearGeometry();
    _mapDirty = false;
    _scanDirty = false;
    if (clearTraj) {
        _trajPts.clear();
        _trajGeo.clearGeometry();
        _trajDirty = false;
    }
}

void M22LidarStreamController::_sendSubTo(const QHostAddress &addr, uint8_t cmd, uint8_t flags)
{
    if (addr.isNull()) {
        return;
    }
    M22CloudSubPkt pkt{};
    pkt.magic = kStreamSubMagic;
    pkt.version = kStreamProtoVer;
    pkt.cmd = cmd;
    pkt.quality = _fineQuality ? 1u : 0u;
    pkt.flags = flags;
    pkt.client_epoch = _clientEpoch;
    _sock.writeDatagram(reinterpret_cast<const char *>(&pkt), sizeof(pkt), addr, static_cast<quint16>(_port));
}

void M22LidarStreamController::_sendSubPacket(uint8_t cmd, uint8_t flags)
{
    if (!_hostOverride.isEmpty()) {
        _sendSubTo(QHostAddress(_hostOverride), cmd, flags);
        return;
    }
    if (!_lockedAddr.isNull() && (_online || cmd == 2u)) {
        _sendSubTo(_lockedAddr, cmd, flags);
        return;
    }
    // Auto-discover RK3588S over Skydroid G20 Ethernet (.144.50) or lab Wi-Fi (.3.8)
    _sendSubTo(QHostAddress(QStringLiteral("192.168.144.50")), cmd, flags);
    _sendSubTo(QHostAddress(QStringLiteral("192.168.3.8")), cmd, flags);
}

void M22LidarStreamController::_onHeartbeatTick()
{
    const qint64 now = _clock.elapsed();
    const qint64 dtMs = now - _lastRateMs;
    if (dtMs >= 500) {
        _rxKbps = (static_cast<double>(_bytesWindow) * 8.0) / static_cast<double>(dtMs);
        _bytesWindow = 0;
        _lastRateMs = now;
    }

    const bool nowOnline = (now - _lastRxMs) <= 2500;
    if (!nowOnline && (now - _lastRxMs) > 3500) {
        _lockedAddr.clear();
    }
    if (_online != nowOnline) {
        _online = nowOnline;
        if (!_online) {
            _rxKbps = 0.0;
        }
    }
    emit statsChanged();

    if (_active) {
        _sendSubPacket(0u, 0u);
    }
}

void M22LidarStreamController::_onReadyRead()
{
    const qint64 now = _clock.elapsed();
    bool gotPose = false;

    while (_sock.hasPendingDatagrams()) {
        const QNetworkDatagram dgram = _sock.receiveDatagram(2048);
        if (!dgram.isValid()) {
            continue;
        }
        const QByteArray payload = dgram.data();
        if (payload.size() < static_cast<int>(sizeof(M22CloudHdr))) {
            continue;
        }

        M22CloudHdr hdr{};
        std::memcpy(&hdr, payload.constData(), sizeof(hdr));
        if (hdr.magic != kStreamDataMagic || hdr.version != kStreamProtoVer) {
            continue;
        }

        _bytesWindow += payload.size();
        _lastRxMs = now;
        _online = true;
        _totalRemoteVox = hdr.total_vox;
        _vehicleArmed = (hdr.flags & 0x01u) != 0;

        const QHostAddress sender = dgram.senderAddress();
        if (!sender.isNull()) {
            const QHostAddress ipv4(sender.toIPv4Address());
            if (_lockedAddr != ipv4) {
                _lockedAddr = ipv4;
                _connectedHost = ipv4.toString();
            }
        }

        if (_remoteMapEpoch != 0 && hdr.map_epoch != _remoteMapEpoch) {
            _resetLocalData(true);
        }
        _remoteMapEpoch = hdr.map_epoch;

        if (hdr.pkt_type == kPktPose) {
            if (payload.size() < static_cast<int>(sizeof(M22CloudHdr) + sizeof(M22CloudPose))) {
                continue;
            }
            M22CloudPose pose{};
            std::memcpy(&pose, payload.constData() + sizeof(M22CloudHdr), sizeof(pose));
            if (std::isfinite(pose.px) && std::isfinite(pose.py) && std::isfinite(pose.pz) &&
                std::isfinite(pose.qw) && std::isfinite(pose.qx) && std::isfinite(pose.qy) && std::isfinite(pose.qz)) {
                _vehiclePos = fluToQt(pose.px, pose.py, pose.pz);
                // Proper rotation mapping FLU -> Qt3D: (w, qx, qy, qz) -> (w, -qy, qz, -qx)
                _vehicleQuat = QQuaternion(pose.qw, -pose.qy, pose.qz, -pose.qx).normalized();
                _hasPose = true;
                gotPose = true;

                if (std::isfinite(pose.z_lo) && std::isfinite(pose.z_hi) && pose.z_hi > pose.z_lo + 0.1f) {
                    if (std::abs(pose.z_lo - _zLo) > 0.15f || std::abs(pose.z_hi - _zHi) > 0.15f) {
                        _zLo = pose.z_lo;
                        _zHi = pose.z_hi;
                        _mapDirty = true;
                    }
                }
                if (std::isfinite(pose.min_range_m)) {
                    _minRangeM = static_cast<double>(pose.min_range_m);
                }

                if (_trajPts.isEmpty() || (_vehiclePos - _trajPts.last()).lengthSquared() >= 0.0064f) {
                    if (_trajPts.size() >= kMaxTrajPts) {
                        _trajPts.removeFirst();
                    }
                    _trajPts.append(_vehiclePos);
                    _trajDirty = true;
                }
            }
        } else if (hdr.pkt_type == kPktMapVoxels || hdr.pkt_type == kPktLiveScan || hdr.pkt_type == kPktMapDelete) {
            const int avail = (payload.size() - static_cast<int>(sizeof(M22CloudHdr))) / static_cast<int>(sizeof(M22Pt6));
            const int cnt = std::min<int>(hdr.count, avail);
            if (cnt <= 0) {
                continue;
            }
            const auto *pts = reinterpret_cast<const M22Pt6 *>(payload.constData() + sizeof(M22CloudHdr));

            if (hdr.pkt_type == kPktMapVoxels) {
                for (int i = 0; i < cnt; ++i) {
                    const quint64 key = packPtKey(pts[i].x_q, pts[i].y_q, pts[i].z_q);
                    if (!_mapIndex.contains(key)) {
                        const QVector3D qt = fluToQt(pts[i].x_q * kPtQuantScaleM,
                                                     pts[i].y_q * kPtQuantScaleM,
                                                     pts[i].z_q * kPtQuantScaleM);
                        if (_mapPts.size() < kMaxMapPts) {
                            const int idx = _mapPts.size();
                            _mapIndex.insert(key, idx);
                            _mapPts.append(qt);
                            _mapKeys.append(key);
                        } else {
                            const int slot = _mapRingCursor;
                            _mapRingCursor = (_mapRingCursor + 1) % kMaxMapPts;
                            _mapIndex.remove(_mapKeys[slot]);
                            _mapKeys[slot] = key;
                            _mapPts[slot] = qt;
                            _mapIndex.insert(key, slot);
                        }
                        _mapDirty = true;
                    }
                }
            } else if (hdr.pkt_type == kPktMapDelete) {
                for (int i = 0; i < cnt; ++i) {
                    const quint64 key = packPtKey(pts[i].x_q, pts[i].y_q, pts[i].z_q);
                    auto it = _mapIndex.find(key);
                    if (it != _mapIndex.end()) {
                        const int slot = it.value();
                        const int last = _mapPts.size() - 1;
                        _mapIndex.erase(it);
                        if (slot != last) {
                            const quint64 movedKey = _mapKeys[last];
                            _mapKeys[slot] = movedKey;
                            _mapPts[slot] = _mapPts[last];
                            _mapIndex.insert(movedKey, slot);
                        }
                        _mapKeys.removeLast();
                        _mapPts.removeLast();
                        if (_mapRingCursor >= _mapPts.size()) {
                            _mapRingCursor = 0;
                        }
                        _mapDirty = true;
                    }
                }
            } else {
                const bool isStart = (hdr.flags & 0x02u) != 0;
                const bool isEnd = (hdr.flags & 0x04u) != 0;
                if (isStart) {
                    _stagingScan.clear();
                    _lastScanStartMs = now;
                }
                for (int i = 0; i < cnt && _stagingScan.size() < kMaxScanPts; ++i) {
                    _stagingScan.append(fluToQt(pts[i].x_q * kPtQuantScaleM,
                                                pts[i].y_q * kPtQuantScaleM,
                                                pts[i].z_q * kPtQuantScaleM));
                }
                if (isEnd || (now - _lastScanStartMs > 180 && !_stagingScan.isEmpty())) {
                    _liveScan = _stagingScan;
                    _scanDirty = true;
                }
            }
        }
    }

    if (gotPose) {
        emit poseChanged();
    }
}

void M22LidarStreamController::_onFlushTick()
{
    const qint64 now = _clock.elapsed();
    if (_scanDirty) {
        _flushScanGeometry();
        _scanDirty = false;
    }
    if (_trajDirty) {
        _flushTrajGeometry();
        _trajDirty = false;
    }
    if (_mapDirty && (now - _lastMapFlushMs >= 220)) {
        _flushMapGeometry();
        _mapDirty = false;
        _lastMapFlushMs = now;
    }
}

void M22LidarStreamController::_flushMapGeometry()
{
    if (_mapPts.isEmpty()) {
        _mapGeo.clearGeometry();
        return;
    }

    const float zInv = 1.0f / std::max(0.4f, _zHi - _zLo);
    const float ceilCutY = _hideCeiling ? std::max(_vehiclePos.y() + 0.95f, _zHi - 0.60f) : 1e6f;

    QByteArray vbuf;
    vbuf.resize(_mapPts.size() * static_cast<int>(7 * sizeof(float)));
    float *out = reinterpret_cast<float *>(vbuf.data());
    int written = 0;

    QVector3D minB(1e6f, 1e6f, 1e6f);
    QVector3D maxB(-1e6f, -1e6f, -1e6f);

    for (const QVector3D &p : std::as_const(_mapPts)) {
        if (p.y() > ceilCutY) {
            continue;
        }
        float r, g, b;
        turboColor((p.y() - _zLo) * zInv, r, g, b);
        *out++ = p.x();
        *out++ = p.y();
        *out++ = p.z();
        *out++ = r;
        *out++ = g;
        *out++ = b;
        *out++ = 1.0f;
        ++written;

        minB.setX(std::min(minB.x(), p.x()));
        minB.setY(std::min(minB.y(), p.y()));
        minB.setZ(std::min(minB.z(), p.z()));
        maxB.setX(std::max(maxB.x(), p.x()));
        maxB.setY(std::max(maxB.y(), p.y()));
        maxB.setZ(std::max(maxB.z(), p.z()));
    }

    if (written == 0) {
        _mapGeo.clearGeometry();
        return;
    }
    vbuf.resize(written * static_cast<int>(7 * sizeof(float)));
    _mapGeo.uploadColoredVertices(vbuf, minB, maxB);
}

void M22LidarStreamController::_flushScanGeometry()
{
    if (_liveScan.isEmpty()) {
        _scanGeo.clearGeometry();
        return;
    }

    const float ceilCutY = _hideCeiling ? std::max(_vehiclePos.y() + 0.95f, _zHi - 0.60f) : 1e6f;
    QByteArray vbuf;
    vbuf.resize(_liveScan.size() * static_cast<int>(7 * sizeof(float)));
    float *out = reinterpret_cast<float *>(vbuf.data());
    int written = 0;

    QVector3D minB(1e6f, 1e6f, 1e6f);
    QVector3D maxB(-1e6f, -1e6f, -1e6f);

    for (const QVector3D &p : std::as_const(_liveScan)) {
        if (p.y() > ceilCutY) {
            continue;
        }
        const float d2 = (p - _vehiclePos).lengthSquared();
        float r, g, b;
        if (d2 < 0.5625f) {  // < 0.75 m proximity alert highlight
            r = 1.0f; g = 0.28f; b = 0.24f;
        } else if (d2 < 1.44f) {  // 0.75..1.2 m caution amber
            r = 1.0f; g = 0.76f; b = 0.22f;
        } else {  // Crisp bright luminous cyan-white live scan
            r = 0.78f; g = 0.96f; b = 1.0f;
        }
        *out++ = p.x();
        *out++ = p.y();
        *out++ = p.z();
        *out++ = r;
        *out++ = g;
        *out++ = b;
        *out++ = 1.0f;
        ++written;

        minB.setX(std::min(minB.x(), p.x()));
        minB.setY(std::min(minB.y(), p.y()));
        minB.setZ(std::min(minB.z(), p.z()));
        maxB.setX(std::max(maxB.x(), p.x()));
        maxB.setY(std::max(maxB.y(), p.y()));
        maxB.setZ(std::max(maxB.z(), p.z()));
    }

    if (written == 0) {
        _scanGeo.clearGeometry();
        return;
    }
    vbuf.resize(written * static_cast<int>(7 * sizeof(float)));
    _scanGeo.uploadColoredVertices(vbuf, minB, maxB);
}

void M22LidarStreamController::_flushTrajGeometry()
{
    if (_trajPts.size() < 2) {
        _trajGeo.clearGeometry();
        return;
    }

    QByteArray vbuf;
    vbuf.resize(_trajPts.size() * static_cast<int>(7 * sizeof(float)));
    float *out = reinterpret_cast<float *>(vbuf.data());

    QVector3D minB(1e6f, 1e6f, 1e6f);
    QVector3D maxB(-1e6f, -1e6f, -1e6f);
    const int n = _trajPts.size();
    const float invN = 1.0f / static_cast<float>(std::max(1, n - 1));

    for (int i = 0; i < n; ++i) {
        const QVector3D &p = _trajPts[i];
        const float u = static_cast<float>(i) * invN;
        const float r = (u < 0.5f) ? (u * 2.0f) : 1.0f;
        const float g = (u < 0.5f) ? 1.0f : (1.0f - (u - 0.5f) * 2.0f);
        const float b = 0.25f;

        *out++ = p.x();
        *out++ = p.y();
        *out++ = p.z();
        *out++ = r;
        *out++ = g;
        *out++ = b;
        *out++ = 1.0f;

        minB.setX(std::min(minB.x(), p.x()));
        minB.setY(std::min(minB.y(), p.y()));
        minB.setZ(std::min(minB.z(), p.z()));
        maxB.setX(std::max(maxB.x(), p.x()));
        maxB.setY(std::max(maxB.y(), p.y()));
        maxB.setZ(std::max(maxB.z(), p.z()));
    }

    _trajGeo.uploadColoredVertices(vbuf, minB, maxB);
}
