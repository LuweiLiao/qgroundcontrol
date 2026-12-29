#pragma once

#include <QtCore/QString>
#include <QtGui/QVector3D>
#include <QtQmlIntegration/QtQmlIntegration>
#include <QtQuick3D/QQuick3DGeometry>

class M22AirframeGeometry : public QQuick3DGeometry
{
    Q_OBJECT
    QML_ELEMENT

    Q_PROPERTY(QString partGroup READ partGroup WRITE setPartGroup NOTIFY partGroupChanged)
    Q_PROPERTY(QVector3D armLPivot READ armLPivot CONSTANT)
    Q_PROPERTY(QVector3D armRPivot READ armRPivot CONSTANT)

public:
    explicit M22AirframeGeometry(QQuick3DObject *parent = nullptr);

    QString partGroup() const { return _partGroup; }
    void setPartGroup(const QString &group);

    QVector3D armLPivot() const;
    QVector3D armRPivot() const;

signals:
    void partGroupChanged();

private:
    void _rebuild();

    QString _partGroup;
};
