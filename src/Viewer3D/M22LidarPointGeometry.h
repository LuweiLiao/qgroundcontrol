#pragma once

#include <QtCore/QByteArray>
#include <QtGui/QVector3D>
#include <QtQmlIntegration/QtQmlIntegration>
#include <QtQuick3D/QQuick3DGeometry>

class M22LidarPointGeometry : public QQuick3DGeometry
{
    Q_OBJECT
    QML_ELEMENT

public:
    explicit M22LidarPointGeometry(QQuick3DObject *parent = nullptr);

    void setPrimitiveMode(QQuick3DGeometry::PrimitiveType mode);
    void uploadColoredVertices(const QByteArray &vertexData, const QVector3D &minB, const QVector3D &maxB);
    void clearGeometry();

private:
    QQuick3DGeometry::PrimitiveType _mode = QQuick3DGeometry::PrimitiveType::Points;
};
