#ifndef REPLAYPAGE_H
#define REPLAYPAGE_H

#include "mapgrid.h"
#include "recording.h"

#include <QElapsedTimer>
#include <QTimer>
#include <QWidget>

class MapView;
class SensorView;
class QComboBox;
class QLabel;
class QListWidget;
class QPushButton;
class QSlider;

// "Recordings" window: pick a recording and play it back in the map view.
class ReplayPage : public QWidget
{
    Q_OBJECT
public:
    ReplayPage(const QString &recordingsDir, const QString &mapsDir, QWidget *parent = nullptr);

    void refreshList();
    void stopPlayback();

signals:
    void backRequested();

private:
    QString m_recordingsDir;
    QString m_mapsDir;
    Recording m_recording;
    MapGrid m_map;
    qint64 m_time = 0;
    QString m_framePath;
    QTimer m_timer;
    QElapsedTimer m_tick;

    QListWidget *m_list;
    MapView *m_mapView;
    SensorView *m_camera;
    QLabel *m_title;
    QLabel *m_info;
    QListWidget *m_events;
    QSlider *m_slider;
    QLabel *m_timeLabel;
    QPushButton *m_playButton;
    QComboBox *m_speed;

    void openRecording(const QString &directory);
    void chooseFolder();
    void togglePlay();
    void seek(qint64 t);
    void advance();
    void render();
};

#endif // REPLAYPAGE_H
