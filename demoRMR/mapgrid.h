#ifndef MAPGRID_H
#define MAPGRID_H

#include <QImage>
#include <QPoint>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <vector>

// Occupancy grid in the AMCL text format:
//   header  "offsetX offsetY res res"  (res = cells per millimetre, offsets in cells)
//   rows    of '0' (free) / '1' (wall); row 0 is the top of the map.
// The world <-> cell conversion matches amcl::worldToGrid:
//   column = floor(x*res - offsetX),  row = H-1 - floor(y*res + offsetY)
class MapGrid
{
public:
    bool load(const QString &path, QString *error);
    bool isLoaded() const { return m_width > 0; }

    QString path() const { return m_path; }
    int width() const { return m_width; }
    int height() const { return m_height; }
    double cellMm() const { return 1.0 / m_res; }

    // World rectangle covered by the grid, in mm (y up).
    QRectF worldBounds() const;

    QPoint worldToCell(const QPointF &mm) const;
    QPointF cellCenter(const QPoint &cell) const;
    bool contains(const QPoint &cell) const;
    bool occupied(const QPoint &cell) const;

    // Distance from the point to the nearest wall cell, in mm (0 outside the map).
    double clearanceMm(const QPointF &mm) const;
    bool isSafe(const QPointF &mm, double radiusMm) const { return clearanceMm(mm) >= radiusMm; }

    // One pixel per cell; walls opaque, free space transparent.
    const QImage &wallImage() const { return m_image; }

private:
    QString m_path;
    int m_width = 0;
    int m_height = 0;
    double m_res = 0.01;
    double m_offsetX = 0.0;
    double m_offsetY = 0.0;
    std::vector<unsigned char> m_cells;
    std::vector<float> m_clearance; // per cell, mm
    QImage m_image;

    void computeClearance();
};

#endif // MAPGRID_H
