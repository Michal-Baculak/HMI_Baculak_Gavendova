/* Pure planning code: no DOM, rendering, or external dependencies. */
(function (root) {
    "use strict";
    const DT = 0.1;
    const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

    function clearance(x, y, obstacles) {
        let distance = Math.min(x, y, 12 - x, 8 - y);
        for (const box of obstacles) {
            const dx = Math.max(box.x - x, 0, x - box.x - box.w);
            const dy = Math.max(box.y - y, 0, y - box.y - box.h);
            distance = Math.min(distance, Math.hypot(dx, dy));
        }
        return distance;
    }

    function cost(x, y, obstacles, settings) {
        const gap = clearance(x, y, obstacles) - settings.radius - settings.margin;
        if (gap <= 0) return 1;
        if (gap >= settings.inflation) return 0;
        return Math.exp(-settings.decay * gap);
    }

    function tolerance(speed, settings) {
        return settings.slowCost + (settings.fastCost - settings.slowCost) * clamp(Math.abs(speed), 0, 1);
    }

    function advance(state, targetV, targetW) {
        const acceleration = Math.abs(targetV) < Math.abs(state.v) ? 0.8 : 0.6;
        const v = state.v + clamp(targetV - state.v, -acceleration * DT, acceleration * DT);
        const w = state.w + clamp(targetW - state.w, -2 * DT, 2 * DT);
        const meanV = (state.v + v) / 2;
        const meanW = (state.w + w) / 2;
        const heading = state.heading + meanW * DT / 2;
        return {x: state.x + meanV * Math.cos(heading) * DT,
            y: state.y + meanV * Math.sin(heading) * DT,
            heading: state.heading + meanW * DT, v, w};
    }

    function admissible(state, obstacles, settings, padding = 0) {
        // Padding conservatively covers translation between discrete samples.
        const padded = {...settings, margin: settings.margin + padding};
        return cost(state.x, state.y, obstacles, padded) < 1 &&
            cost(state.x, state.y, obstacles, padded) <= tolerance(state.v, settings);
    }

    function canBrake(state, obstacles, settings) {
        let current = state;
        for (let i = 0; i < 30; i++) {
            const next = advance(current, 0, 0);
            const padding = Math.max(Math.abs(current.v), Math.abs(next.v)) * DT;
            if (!admissible(next, obstacles, settings, padding)) return false;
            current = next;
            if (Math.abs(current.v) < 0.001 && Math.abs(current.w) < 0.001) return true;
        }
        return false;
    }

    function reference(initial, settings) {
        const path = [initial];
        for (let i = 0; i < Math.round(settings.horizon / DT); i++) {
            path.push(advance(path[path.length - 1], settings.speed, settings.turn));
        }
        return path;
    }

    function plan(initial, obstacles, settings) {
        const desired = reference(initial, settings);
        if (!admissible(initial, obstacles, settings)) {
            return {desired, path: [], status: "Initial pose/speed exceeds the cost limit. Move the robot or reduce initial speed."};
        }
        if (!canBrake(initial, obstacles, settings)) {
            return {desired, path: [], status: "No admissible braking continuation from this initial state."};
        }
        let beam = [{state: initial, path: [initial], score: 0}];
        const speeds = [settings.speed, settings.speed * 0.65, settings.speed * 0.3, 0];
        const turns = [...new Set([settings.turn, -1.2, -0.7, -0.3, 0, 0.3, 0.7, 1.2])];
        const levels = Math.ceil((desired.length - 1) / 5);
        for (let level = 0; level < levels; level++) {
            const candidates = [];
            for (const node of beam) {
                for (const v of speeds) {
                    for (const w of turns) {
                        // A zero translation request must not introduce translation.
                        if (settings.speed === 0 && v !== 0) continue;
                        let state = node.state;
                        let score = node.score;
                        const segment = [];
                        let valid = true;
                        for (let step = 0; step < 5 && node.path.length + step < desired.length; step++) {
                            const next = advance(state, v, w);
                            const padding = Math.max(Math.abs(state.v), Math.abs(next.v)) * DT;
                            if (!admissible(next, obstacles, settings, padding) || !canBrake(next, obstacles, settings)) {
                                valid = false;
                                break;
                            }
                            const target = desired[node.path.length + step];
                            const error = (next.x - target.x) ** 2 + (next.y - target.y) ** 2;
                            const headingError = Math.atan2(Math.sin(next.heading - target.heading), Math.cos(next.heading - target.heading));
                            score += DT * (0.15 * error + 0.08 * headingError ** 2 +
                                10 * (next.v - settings.speed) ** 2 +
                                0.1 * cost(next.x, next.y, obstacles, settings) +
                                0.05 * (next.w - state.w) ** 2);
                            segment.push(next);
                            state = next;
                        }
                        if (valid) candidates.push({state, path: node.path.concat(segment), score});
                    }
                }
            }
            if (candidates.length === 0) return {desired, path: [], status: "Search exhausted. No trajectory returned; do not continue an old plan."};
            candidates.sort((a, b) => a.score - b.score);
            // Keep spatially distinct states so one early turn does not consume the beam.
            const occupied = new Set();
            beam = [];
            for (const candidate of candidates) {
                const s = candidate.state;
                const key = [Math.round(s.x / 0.2), Math.round(s.y / 0.2),
                    Math.round(s.heading / 0.3), Math.round(s.v / 0.2)].join(",");
                if (occupied.has(key)) continue;
                occupied.add(key);
                beam.push(candidate);
                if (beam.length === 50) break;
            }
        }
        return {desired, path: beam[0].path, status: "Valid trajectory found"};
    }

    const api = {clearance, cost, tolerance, advance, admissible, canBrake, reference, plan};
    if (typeof module !== "undefined") module.exports = api;
    else root.Navigation = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
