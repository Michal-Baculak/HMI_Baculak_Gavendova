#pragma once

#include "navigation_worker.h"

struct PlanningRequest {
    NavigationSnapshot snapshot;
    navigation::VelocityCommand intent;
    navigation::MotionLimits limits;
    navigation::PlannerConfig config;
    navigation::DwaConfig dwa;
    quint64 control_epoch = 0;
};

struct PlanningResult {
    navigation::PlanResult plan;
    navigation::VelocityCommand intent;
    navigation::MotionLimits limits;
    double position_error = 0.0;
    double heading_error = 0.0;
    quint64 control_epoch = 0;
    quint64 map_generation = 0;
};

Q_DECLARE_METATYPE(PlanningRequest)
Q_DECLARE_METATYPE(PlanningResult)

// Display-only DWA previews in manual mode. Assisted control computes synchronously
// from the newest snapshot and never executes a worker result.
class PlanningWorker : public QObject {
    Q_OBJECT
public slots:
    void makePlan(const PlanningRequest& request);
signals:
    void planReady(const PlanningResult& result);
};
