#include "M22LidarPointGeometry.h"

M22LidarPointGeometry::M22LidarPointGeometry(QQuick3DObject *parent)
    : QQuick3DGeometry(parent)
{
    setBounds(QVector3D(-10.0f, -10.0f, -10.0f), QVector3D(10.0f, 10.0f, 10.0f));
}

void M22LidarPointGeometry::setPrimitiveMode(QQuick3DGeometry::PrimitiveType mode)
{
    _mode = mode;
}

void M22LidarPointGeometry::uploadColoredVertices(const QByteArray &vertexData,
                                                  const QVector3D &minB,
                                                  const QVector3D &maxB)
{
    clear();
    if (vertexData.isEmpty()) {
        setBounds(QVector3D(-10.0f, -10.0f, -10.0f), QVector3D(10.0f, 10.0f, 10.0f));
        update();
        return;
    }

    constexpr int kStride = 7 * sizeof(float);  // pos(3f) + rgba(4f)
    setVertexData(vertexData);
    setStride(kStride);
    setPrimitiveType(_mode);
    setBounds(minB, maxB);
    addAttribute(QQuick3DGeometry::Attribute::PositionSemantic, 0, QQuick3DGeometry::Attribute::F32Type);
    addAttribute(QQuick3DGeometry::Attribute::ColorSemantic, 3 * sizeof(float), QQuick3DGeometry::Attribute::F32Type);
    update();
}

void M22LidarPointGeometry::clearGeometry()
{
    clear();
    setBounds(QVector3D(-10.0f, -10.0f, -10.0f), QVector3D(10.0f, 10.0f, 10.0f));
    update();
}
