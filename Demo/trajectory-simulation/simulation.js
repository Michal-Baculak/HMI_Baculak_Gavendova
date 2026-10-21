/* Trajectory feedback, a simple imperfect plant, and execution safety. */
(function (root) {
    "use strict";
    const nav = typeof module !== "undefined" ? require("../shared/planner.js") : root.Navigation;
    const DT = 0.1;
    const clamp = (value, low, high) => Math.max(low, Math.min(high, value));
    const angle = value => Math.atan2(Math.sin(value), Math.cos(value));

    function track(state, target, settings) {
        const dx = target.x - state.x;
        const dy = target.y - state.y;
        // Target is the current-time sample; next-step velocities are feedforward.
        const along = Math.cos(state.heading) * dx + Math.sin(state.heading) * dy;
        const across = -Math.sin(state.heading) * dx + Math.cos(state.heading) * dy;
        const direction = settings.speed < 0 ? -1 : 1;
        let v = target.nextV + 0.8 * along;
        v = clamp(v, Math.min(0, settings.speed), Math.max(0, settings.speed));
        const w = clamp(target.nextW + 1.5 * angle(target.heading - state.heading) +
            1.2 * direction * across, -1.5, 1.5);
        return {v, w};
    }

    function plant(state, command, response) {
        const braking = Math.abs(command.v) < Math.abs(state.v);
        const acceleration = braking ? 0.8 : 0.6 * response;
        const v = state.v + clamp(command.v - state.v, -acceleration * DT, acceleration * DT);
        const w = state.w + clamp(command.w - state.w, -2 * response * DT, 2 * response * DT);
        const meanV = (state.v + v) / 2;
        const meanW = (state.w + w) / 2;
        return {x: state.x + meanV * Math.cos(state.heading + meanW * DT / 2) * DT,
            y: state.y + meanV * Math.sin(state.heading + meanW * DT / 2) * DT,
            heading: state.heading + meanW * DT, v, w};
    }

    function execute(state, target, obstacles, settings, response) {
        const command = target ? track(state, target, settings) : {v: 0, w: 0};
        const next = plant(state, command, response);
        const padding = Math.max(Math.abs(state.v), Math.abs(next.v)) * DT;
        if (nav.admissible(next, obstacles, settings, padding) && nav.canBrake(next, obstacles, settings)) {
            return {state: next, braking: !target, blocked: false};
        }
        // Match the exact braking model used to certify plans.
        const brake = nav.advance(state, 0, 0);
        const brakePadding = Math.max(Math.abs(state.v), Math.abs(brake.v)) * DT;
        if (nav.admissible(brake, obstacles, settings, brakePadding) && nav.canBrake(brake, obstacles, settings)) {
            return {state: brake, braking: true, blocked: false};
        }
        return {state, braking: true, blocked: true};
    }

    const api = {track, plant, execute};
    if (typeof module !== "undefined") module.exports = api;
    else root.Simulation = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
