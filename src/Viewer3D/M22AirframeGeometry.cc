#include "M22AirframeGeometry.h"

#include <QtCore/QByteArray>
#include <QtCore/QFile>
#include <QtCore/QHash>
#include <QtCore/QJsonArray>
#include <QtCore/QJsonDocument>
#include <QtCore/QJsonObject>
#include <QtCore/QMutex>
#include <QtCore/QMutexLocker>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace {

struct CachedMeshGroup {
    QByteArray vertices;
    QVector3D minB{0.0f, 0.0f, 0.0f};
    QVector3D maxB{0.0f, 0.0f, 0.0f};
    int stride = 40;
    QQuick3DGeometry::PrimitiveType primType = QQuick3DGeometry::PrimitiveType::Triangles;
    bool hasNormals = true;
};

struct AirframeCache {
    bool loaded = false;
    QHash<QString, CachedMeshGroup> groups;
    QVector3D armLPivotQt{-0.027f, 0.034f, 0.0f};
    QVector3D armRPivotQt{0.027f, 0.034f, 0.0f};
};

// Orthonormal proper rotation (det = +1) from M22 base_link FLU (+X fwd, +Y left, +Z up)
// to QtQuick3D (+X right, +Y up, +Z back): (x_qt, y_qt, z_qt) = (-y_flu, z_flu, -x_flu)
inline QVector3D fluToQt(float x, float y, float z)
{
    return QVector3D(-y, z, -x);
}

void pushLineVert(QByteArray &out, const QVector3D &p, float r, float g, float b, float a,
                  QVector3D &minB, QVector3D &maxB, bool &first)
{
    const float rec[7] = {p.x(), p.y(), p.z(), r, g, b, a};
    out.append(reinterpret_cast<const char *>(rec), sizeof(rec));
    if (first) {
        minB = maxB = p;
        first = false;
    } else {
        minB.setX(std::min(minB.x(), p.x()));
        minB.setY(std::min(minB.y(), p.y()));
        minB.setZ(std::min(minB.z(), p.z()));
        maxB.setX(std::max(maxB.x(), p.x()));
        maxB.setY(std::max(maxB.y(), p.y()));
        maxB.setZ(std::max(maxB.z(), p.z()));
    }
}

void buildAxesGroup(CachedMeshGroup &g)
{
    g.stride = 7 * sizeof(float);
    g.primType = QQuick3DGeometry::PrimitiveType::Lines;
    g.hasNormals = false;
    bool first = true;
    // FLU axes: +X forward (red), +Y left (green), +Z up (blue)
    const QVector3D o(0.0f, 0.0f, 0.0f);
    pushLineVert(g.vertices, o, 1.0f, 0.28f, 0.28f, 1.0f, g.minB, g.maxB, first);
    pushLineVert(g.vertices, fluToQt(0.78f, 0.0f, 0.0f), 1.0f, 0.28f, 0.28f, 1.0f, g.minB, g.maxB, first);

    pushLineVert(g.vertices, o, 0.25f, 0.95f, 0.40f, 1.0f, g.minB, g.maxB, first);
    pushLineVert(g.vertices, fluToQt(0.0f, 0.58f, 0.0f), 0.25f, 0.95f, 0.40f, 1.0f, g.minB, g.maxB, first);

    pushLineVert(g.vertices, o, 0.35f, 0.68f, 1.0f, 1.0f, g.minB, g.maxB, first);
    pushLineVert(g.vertices, fluToQt(0.0f, 0.0f, 0.40f), 0.35f, 0.68f, 1.0f, 1.0f, g.minB, g.maxB, first);
}

void buildGridGroup(CachedMeshGroup &g)
{
    g.stride = 7 * sizeof(float);
    g.primType = QQuick3DGeometry::PrimitiveType::Lines;
    g.hasNormals = false;
    bool first = true;
    constexpr int kHalf = 10;
    constexpr float kStep = 1.0f;
    const float extent = kHalf * kStep;
    for (int i = -kHalf; i <= kHalf; ++i) {
        const float v = i * kStep;
        const bool major = (i == 0);
        const float r = major ? 0.24f : 0.14f;
        const float gr = major ? 0.32f : 0.19f;
        const float b = major ? 0.42f : 0.26f;
        pushLineVert(g.vertices, QVector3D(-extent, 0.0f, v), r, gr, b, 1.0f, g.minB, g.maxB, first);
        pushLineVert(g.vertices, QVector3D(extent, 0.0f, v), r, gr, b, 1.0f, g.minB, g.maxB, first);
        pushLineVert(g.vertices, QVector3D(v, 0.0f, -extent), r, gr, b, 1.0f, g.minB, g.maxB, first);
        pushLineVert(g.vertices, QVector3D(v, 0.0f, extent), r, gr, b, 1.0f, g.minB, g.maxB, first);
    }
}

AirframeCache &getCache()
{
    static QMutex mutex;
    static AirframeCache cache;
    QMutexLocker lock(&mutex);
    if (cache.loaded) {
        return cache;
    }
    cache.loaded = true;

    CachedMeshGroup axes;
    buildAxesGroup(axes);
    cache.groups.insert(QStringLiteral("axes"), std::move(axes));

    CachedMeshGroup grid;
    buildGridGroup(grid);
    cache.groups.insert(QStringLiteral("grid"), std::move(grid));

    QFile f(QStringLiteral(":/qml/QGroundControl/Viewer3D/Models3D/m22_airframe_mesh.json"));
    if (!f.open(QIODevice::ReadOnly)) {
        return cache;
    }
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll());
    if (!doc.isObject()) {
        return cache;
    }
    const QJsonObject root = doc.object();
    const float scaleM = static_cast<float>(root.value(QStringLiteral("scale_m")).toDouble(0.0002));

    const QJsonObject pivots = root.value(QStringLiteral("pivots")).toObject();
    const auto parsePivot = [](const QJsonArray &arr, const QVector3D &fallback) {
        if (arr.size() == 3) {
            return fluToQt(static_cast<float>(arr[0].toDouble()),
                           static_cast<float>(arr[1].toDouble()),
                           static_cast<float>(arr[2].toDouble()));
        }
        return fallback;
    };
    cache.armLPivotQt = parsePivot(pivots.value(QStringLiteral("arm_l")).toArray(), cache.armLPivotQt);
    cache.armRPivotQt = parsePivot(pivots.value(QStringLiteral("arm_r")).toArray(), cache.armRPivotQt);

    QHash<QString, bool> firstFlag;
    const QJsonArray parts = root.value(QStringLiteral("parts")).toArray();
    for (const QJsonValue &pv : parts) {
        const QJsonObject obj = pv.toObject();
        const QString grpName = obj.value(QStringLiteral("group")).toString(QStringLiteral("body"));
        const QByteArray vb = QByteArray::fromBase64(obj.value(QStringLiteral("v_b64")).toString().toLatin1());
        const QByteArray ib = QByteArray::fromBase64(obj.value(QStringLiteral("i_b64")).toString().toLatin1());
        const int nVerts = vb.size() / static_cast<int>(3 * sizeof(int16_t));
        const int nIdx = ib.size() / static_cast<int>(sizeof(uint16_t));
        if (nVerts <= 0 || nIdx < 3) {
            continue;
        }
        const auto *verts = reinterpret_cast<const int16_t *>(vb.constData());
        const auto *idx = reinterpret_cast<const uint16_t *>(ib.constData());

        const QJsonArray colArr = obj.value(QStringLiteral("color")).toArray();
        const auto srgbToLinear = [](float c) {
            c = std::clamp(c, 0.0f, 1.0f);
            return std::pow(c, 2.2f);
        };
        const float cr = srgbToLinear(colArr.size() >= 3 ? static_cast<float>(colArr[0].toDouble(0.6)) : 0.6f);
        const float cg = srgbToLinear(colArr.size() >= 3 ? static_cast<float>(colArr[1].toDouble(0.65)) : 0.65f);
        const float cb = srgbToLinear(colArr.size() >= 3 ? static_cast<float>(colArr[2].toDouble(0.7)) : 0.7f);

        auto &dst = cache.groups[grpName];
        if (!firstFlag.contains(grpName)) {
            dst.stride = 10 * sizeof(float);
            dst.primType = QQuick3DGeometry::PrimitiveType::Triangles;
            dst.hasNormals = true;
            firstFlag.insert(grpName, true);
        }
        bool &first = firstFlag[grpName];

        const int oldSize = dst.vertices.size();
        const int triCount = nIdx / 3;
        dst.vertices.resize(oldSize + triCount * 3 * dst.stride);
        float *out = reinterpret_cast<float *>(dst.vertices.data() + oldSize);

        for (int t = 0; t + 2 < nIdx; t += 3) {
            const int i0 = idx[t];
            const int i1 = idx[t + 1];
            const int i2 = idx[t + 2];
            if (i0 >= nVerts || i1 >= nVerts || i2 >= nVerts) {
                continue;
            }
            const QVector3D p0 = fluToQt(verts[i0 * 3] * scaleM, verts[i0 * 3 + 1] * scaleM, verts[i0 * 3 + 2] * scaleM);
            const QVector3D p1 = fluToQt(verts[i1 * 3] * scaleM, verts[i1 * 3 + 1] * scaleM, verts[i1 * 3 + 2] * scaleM);
            const QVector3D p2 = fluToQt(verts[i2 * 3] * scaleM, verts[i2 * 3 + 1] * scaleM, verts[i2 * 3 + 2] * scaleM);

            QVector3D n = QVector3D::crossProduct(p1 - p0, p2 - p0);
            const float nl = n.length();
            if (nl > 1e-8f) {
                n /= nl;
            } else {
                n = QVector3D(0.0f, 1.0f, 0.0f);
            }

            const QVector3D triPts[3] = {p0, p1, p2};
            for (const QVector3D &p : triPts) {
                *out++ = p.x();
                *out++ = p.y();
                *out++ = p.z();
                *out++ = n.x();
                *out++ = n.y();
                *out++ = n.z();
                *out++ = cr;
                *out++ = cg;
                *out++ = cb;
                *out++ = 1.0f;

                if (first) {
                    dst.minB = dst.maxB = p;
                    first = false;
                } else {
                    dst.minB.setX(std::min(dst.minB.x(), p.x()));
                    dst.minB.setY(std::min(dst.minB.y(), p.y()));
                    dst.minB.setZ(std::min(dst.minB.z(), p.z()));
                    dst.maxB.setX(std::max(dst.maxB.x(), p.x()));
                    dst.maxB.setY(std::max(dst.maxB.y(), p.y()));
                    dst.maxB.setZ(std::max(dst.maxB.z(), p.z()));
                }
            }
        }
        const int writtenBytes = static_cast<int>(reinterpret_cast<char *>(out) - dst.vertices.data());
        dst.vertices.resize(writtenBytes);
    }
    return cache;
}

}  // namespace

M22AirframeGeometry::M22AirframeGeometry(QQuick3DObject *parent)
    : QQuick3DGeometry(parent)
{
}

void M22AirframeGeometry::setPartGroup(const QString &group)
{
    if (_partGroup == group) {
        return;
    }
    _partGroup = group;
    emit partGroupChanged();
    _rebuild();
}

QVector3D M22AirframeGeometry::armLPivot() const
{
    return getCache().armLPivotQt;
}

QVector3D M22AirframeGeometry::armRPivot() const
{
    return getCache().armRPivotQt;
}

void M22AirframeGeometry::_rebuild()
{
    clear();
    const auto &cache = getCache();
    const auto it = cache.groups.constFind(_partGroup);
    if (it == cache.groups.constEnd() || it->vertices.isEmpty()) {
        setBounds(QVector3D(-1.0f, -1.0f, -1.0f), QVector3D(1.0f, 1.0f, 1.0f));
        update();
        return;
    }

    const CachedMeshGroup &g = it.value();
    setVertexData(g.vertices);
    setStride(g.stride);
    setPrimitiveType(g.primType);
    setBounds(g.minB, g.maxB);

    addAttribute(QQuick3DGeometry::Attribute::PositionSemantic, 0, QQuick3DGeometry::Attribute::F32Type);
    if (g.hasNormals) {
        addAttribute(QQuick3DGeometry::Attribute::NormalSemantic, 3 * sizeof(float), QQuick3DGeometry::Attribute::F32Type);
        addAttribute(QQuick3DGeometry::Attribute::ColorSemantic, 6 * sizeof(float), QQuick3DGeometry::Attribute::F32Type);
    } else {
        addAttribute(QQuick3DGeometry::Attribute::ColorSemantic, 3 * sizeof(float), QQuick3DGeometry::Attribute::F32Type);
    }
    update();
}
