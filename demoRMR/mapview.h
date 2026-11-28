#ifndef MAPVIEW_H
#define MAPVIEW_H

#include "geometry.h"
#include "mission.h"

#include <QElapsedTimer>
#include <QImage>
#include <QTimer>
#include <QWidget>

class MapGrid;

// Draws the map scaled to the widget (aspect ratio kept) together with the robot,
// mission route and sensor data, and turns mouse/touch input into editing requests.
// All coordinates exchanged with the outside are world millimetres.
class MapView : public QWidget
{
    Q_OBJECT
public:
    // AddOperation places Operation 1 (turn) points, AddWait places Operation 2 (wait) points.
    enum class Tool { None, AddTransit, AddOperation, AddWait, Remove, Move, SetPose, SetDock };

    struct Scene
    {
        QVector<Waypoint> points;
        int activeIndex = -1;          // current mission target, -1 when planning
        bool routeFromRobot = true;    // draw the leg robot -> next point (off in replay)
        bool hasRobot = false;
        Pose robot;
        bool hasGhost = false;         // secondary pose (raw AMCL in replay)
        Pose ghost;
        QVector<QPointF> trail;
        QVector<QPointF> lidar;
        QVector<QPointF> collisions;   // where a route leg hits a wall
        QVector<int> blockedLegs;
        QVector<QPointF> obstacles;    // unmapped obstacles, drawn as blinking warnings
        bool hasDock = false;
        Pose dock;
        QVector<QPointF> balls;        // found objects, drawn as full red circles
    };

    explicit MapView(QWidget *parent = nullptr);

    void setMap(const MapGrid *map);
    void setScene(const Scene &scene);
    void setTool(Tool tool);
    Tool tool() const { return m_tool; }
    void showRejected(const QPointF &world);
    // Picture shown in the middle of the map (half of its size); a null image hides it.
    void setPopup(const QImage &image);

    QPointF toWidget(const QPointF &world) const;
    QPointF toWorld(const QPointF &widgetPos) const;
    // Where the map is drawn inside the widget (empty without a map).
    QRectF mapRect() const;

signals:
    void mapRectChanged();                        // the map was loaded or the widget resized
    void addRequested(const QPointF &world, PointType type);
    void removeRequested(int index);              // -1: nothing under the finger
    // An operation tool tapped on an existing point of another type: change it to 'type'.
    void typeChangeRequested(int index, PointType type);
    void dockRemoveRequested();                   // Remove tool tapped on the dock
    void moveRequested(int index, const QPointF &world);
    void poseRequested(const Pose &pose);
    void dockRequested(const Pose &pose);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void leaveEvent(QEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    const MapGrid *m_map = nullptr;
    QImage m_unsafeImage;
    Scene m_scene;
    Tool m_tool = Tool::None;

    bool m_hovering = false;
    QPointF m_hoverWidget;
    int m_dragIndex = -1;
    QPointF m_dragWidget;
    bool m_settingPose = false;
    QPointF m_poseStart;
    QPointF m_poseEnd;
    QPointF m_rejected;
    QElapsedTimer m_rejectedClock;
    QTimer m_blinkTimer;
    bool m_blinkOn = true;
    QImage m_popup;

    double pixelsPerMm() const;
    int pointAt(const QPointF &widgetPos) const;
    // Point under the finger that the active operation tool would convert, otherwise -1.
    int convertiblePointAt(const QPointF &widgetPos) const;
    bool dockAt(const QPointF &widgetPos) const;
    void buildUnsafeImage();
    void drawRoute(QPainter &p);
    void drawPoints(QPainter &p);
    void drawRobot(QPainter &p, const Pose &pose, const QColor &color, bool filled);
    void drawWarning(QPainter &p, const QPointF &center, double size);
};

#endif // MAPVIEW_H
