#include "planning_worker.h"
#include <exception>

void PlanningWorker::makePlan(const PlanningRequest& request)
{
    PlanningResult result;
    result.intent = request.intent;
    result.limits = request.limits;
    result.control_epoch = request.control_epoch;
    result.map_generation = request.snapshot.generation;
    try {
        navigation::TrajectoryPlanner planner(request.config);
        if (request.snapshot.has_odometry && request.snapshot.costmap) {
            result.plan = planner.plan(request.snapshot.state, request.intent,
                request.limits, *request.snapshot.costmap, request.preferred_turn);
        } else result.plan.reason = "Waiting for odometry and costmap";
    } catch (const std::exception& error) {
        result.plan.reason = error.what();
    }
    emit planReady(result);
}
