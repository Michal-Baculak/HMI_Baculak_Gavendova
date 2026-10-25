#pragma once

#include "navigation_worker.h"

struct PlanningRequest {
    NavigationSnapshot snapshot;
    navigation::VelocityCommand intent;
    navigation::MotionLimits limits;
    navigation::PlannerConfig config;
    navigation::DwaConfig dwa;
    navigation::MppiConfig mppi;
    navigation::ControllerKind controller = navigation::ControllerKind::Dwa;
    quint64 control_epoch = 0;
};

struct PlanningResult {
    bool assisted = false; // Manual previews show intent; assisted predictions are selected for execution.
    navigation::PlanResult plan;
    navigation::VelocityCommand intent;
    navigation::MotionLimits limits;
    double position_error = 0.0;
    double heading_error = 0.0;
    int evaluated_samples = 0;
    int valid_samples = 0;
    bool budget_hit = false;
    quint64 control_epoch = 0;
    quint64 map_generation = 0;
};

Q_DECLARE_METATYPE(PlanningRequest)
Q_DECLARE_METATYPE(PlanningResult)

// Display-only controller previews in manual mode. Assisted control computes synchronously
// from the newest snapshot and never executes a worker result.
class PlanningWorker : public QObject {
    Q_OBJECT
public slots:
    void makePlan(const PlanningRequest& request);
signals:
    void planReady(const PlanningResult& result);
};
