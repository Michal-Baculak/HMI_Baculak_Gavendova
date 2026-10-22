#pragma once

#include "navigation_worker.h"

struct PlanningRequest {
    NavigationSnapshot snapshot;
    navigation::VelocityCommand intent;
    navigation::MotionLimits limits;
    navigation::PlannerConfig config;
    quint64 control_epoch = 0;
    double preferred_turn = 0.0;
};

struct PlanningResult {
    navigation::PlanResult plan;
    navigation::VelocityCommand intent;
    navigation::MotionLimits limits;
    quint64 control_epoch = 0;
    quint64 map_generation = 0;
};

Q_DECLARE_METATYPE(PlanningRequest)
Q_DECLARE_METATYPE(PlanningResult)

class PlanningWorker : public QObject {
    Q_OBJECT
public slots:
    void makePlan(const PlanningRequest& request);
signals:
    void planReady(const PlanningResult& result);
};
