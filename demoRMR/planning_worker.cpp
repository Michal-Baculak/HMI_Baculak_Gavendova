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
        navigation::DwaController controller(request.dwa, request.config);
        if (request.snapshot.has_odometry && request.snapshot.costmap) {
            const navigation::DwaResult selected = controller.compute(request.snapshot.state, request.intent,
                request.limits, *request.snapshot.costmap);
            result.plan = selected.plan;
            result.position_error = selected.position_error;
            result.heading_error = selected.heading_error;
        } else result.plan.reason = "Waiting for odometry and costmap";
    } catch (const std::exception& error) {
        result.plan.reason = error.what();
    }
    emit planReady(result);
}
