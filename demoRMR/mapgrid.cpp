#include "mapgrid.h"

#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QStringList>
#include <QTextStream>
#include <algorithm>
#include <cmath>

bool MapGrid::load(const QString &path, QString *error)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        *error = QString("Cannot open %1").arg(QFileInfo(path).fileName());
        return false;
    }
    QTextStream in(&file);
    const QStringList header = in.readLine().simplified().split(' ');
    bool ok[4] = {false, false, false, false};
    double values[4] = {0, 0, 0, 0};
    for (int i = 0; i < 4 && i < header.size(); ++i)
        values[i] = header[i].toDouble(&ok[i]);
    if (header.size() < 4 || !ok[0] || !ok[1] || !ok[2] || values[2] <= 0.0) {
        *error = "Not a map file: the first line must be \"offsetX offsetY resolution resolution\".";
        return false;
    }

    QStringList rows;
    while (!in.atEnd()) {
        const QString line = in.readLine().trimmed();
        if (!line.isEmpty())
            rows << line;
    }
    if (rows.isEmpty()) {
        *error = "The map file contains no grid rows.";
        return false;
    }
    const int width = rows.first().size();
    for (int r = 0; r < rows.size(); ++r) {
        const QString &row = rows[r];
        if (row.size() != width || row.contains(QRegularExpression("[^01]"))) {
            *error = QString("Map row %1 is malformed (expected %2 characters of 0/1).").arg(r + 1).arg(width);
            return false;
        }
    }

    m_path = path;
    m_offsetX = values[0];
    m_offsetY = values[1];
    m_res = values[2];
    m_width = width;
    m_height = rows.size();
    m_cells.assign(size_t(m_width) * m_height, 0);
    m_image = QImage(m_width, m_height, QImage::Format_ARGB32);
    m_image.fill(Qt::transparent);
    for (int r = 0; r < m_height; ++r)
        for (int c = 0; c < m_width; ++c)
            if (rows[r][c] == '1') {
                m_cells[size_t(r) * m_width + c] = 1;
                m_image.setPixel(c, r, qRgba(0, 0, 0, 255));
            }
    computeClearance();
    return true;
}

QRectF MapGrid::worldBounds() const
{
    const double cell = cellMm();
    // Column 0 starts at x = offsetX/res; the top row ends at y = (H - offsetY)/res.
    return QRectF(m_offsetX * cell, -m_offsetY * cell, m_width * cell, m_height * cell);
}

QPoint MapGrid::worldToCell(const QPointF &mm) const
{
    const int col = int(std::floor(mm.x() * m_res - m_offsetX));
    const int row = m_height - 1 - int(std::floor(mm.y() * m_res + m_offsetY));
    return QPoint(col, row);
}

QPointF MapGrid::cellCenter(const QPoint &cell) const
{
    const double x = (cell.x() + 0.5 + m_offsetX) / m_res;
    const double y = (m_height - 1 - cell.y() + 0.5 - m_offsetY) / m_res;
    return QPointF(x, y);
}

bool MapGrid::contains(const QPoint &cell) const
{
    return cell.x() >= 0 && cell.y() >= 0 && cell.x() < m_width && cell.y() < m_height;
}

bool MapGrid::occupied(const QPoint &cell) const
{
    return !contains(cell) || m_cells[size_t(cell.y()) * m_width + cell.x()] != 0;
}

double MapGrid::clearanceMm(const QPointF &mm) const
{
    const QPoint cell = worldToCell(mm);
    if (!contains(cell))
        return 0.0;
    return m_clearance[size_t(cell.y()) * m_width + cell.x()];
}

void MapGrid::computeClearance()
{
    // Brute-force distance transform limited to a search window: maps are small
    // (about 100x100 cells) so this runs once in a few milliseconds.
    const float limitMm = 1500.0f;
    const double cell = cellMm();
    const int window = int(std::ceil(limitMm / cell));
    m_clearance.assign(m_cells.size(), limitMm);
    for (int r = 0; r < m_height; ++r) {
        for (int c = 0; c < m_width; ++c) {
            if (!m_cells[size_t(r) * m_width + c])
                continue;
            for (int dr = -window; dr <= window; ++dr) {
                const int rr = r + dr;
                if (rr < 0 || rr >= m_height)
                    continue;
                for (int dc = -window; dc <= window; ++dc) {
                    const int cc = c + dc;
                    if (cc < 0 || cc >= m_width)
                        continue;
                    // Distance between cell centres minus half a cell: the wall edge.
                    const float d = float(std::max(0.0, std::hypot(dr, dc) * cell - cell / 2.0));
                    float &slot = m_clearance[size_t(rr) * m_width + cc];
                    slot = std::min(slot, d);
                }
            }
        }
    }
    for (size_t i = 0; i < m_cells.size(); ++i)
        if (m_cells[i])
            m_clearance[i] = 0.0f;
}
