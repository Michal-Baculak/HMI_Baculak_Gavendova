/* Small reactive controllers over the demo's known map. All angles are world angles. */
(function (root) {
    "use strict";
    const nav = typeof module !== "undefined" ? require("../shared/planner.js") : root.Navigation;
    const TAU = 2 * Math.PI;
    const BINS = 72;
    const STEP = TAU / BINS;
    const angle = x => Math.atan2(Math.sin(x), Math.cos(x));
    const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
    const difference = (a, b) => Math.abs(angle(a - b));

    function valleys(blocked) {
        const first = blocked.findIndex(Boolean);
        if (first < 0) return [{start: 0, count: BINS}];
        const result = [];
        let run = null;
        for (let offset = 1; offset <= BINS; offset++) {
            const index = (first + offset) % BINS;
            if (!blocked[index]) {
                if (!run) run = {start: first + offset, count: 0};
                run.count++;
            } else if (run) {
                result.push(run);
                run = null;
            }
        }
        return result;
    }

    function histogram(state, intent, obstacles, settings, memory, gapMode) {
        const density = Array(BINS).fill(0);
        const range = settings.range;
        if (gapMode) {
            // Raycast already-inflated cost: no second footprint inflation here.
            for (let bin = 0; bin < BINS; bin++) {
                const heading = bin * STEP;
                for (let r = 0.1; r <= range; r += 0.1) {
                    const probe = {...state, x: state.x + r * Math.cos(heading),
                        y: state.y + r * Math.sin(heading), v: intent.v};
                    if (!nav.admissible(probe, obstacles, settings, 0.08)) {
                        density[bin] = 1;
                        break;
                    }
                }
            }
        } else {
            // Occupied 10 cm cells project into enlarged angular sectors (VFH+).
            // Include the speed-dependent forbidden soft band in the enlargement.
            const limit = nav.tolerance(Math.max(Math.abs(intent.v), Math.abs(state.v)), settings);
            const soft = Math.min(settings.inflation, -Math.log(limit) / settings.decay);
            const radius = settings.radius + settings.margin + soft + Math.SQRT2 * 0.05;
            for (let x = state.x - range; x <= state.x + range; x += 0.1) {
                for (let y = state.y - range; y <= state.y + range; y += 0.1) {
                    const distance = Math.hypot(x - state.x, y - state.y);
                    if (distance > range || nav.clearance(x, y, obstacles) > Math.SQRT2 * 0.05) continue;
                    const bearing = Math.atan2(y - state.y, x - state.x);
                    const spread = distance <= radius ? Math.PI : Math.asin(radius / distance);
                    const magnitude = 0.01 * (1 - distance * distance / (range * range));
                    for (let bin = 0; bin < BINS; bin++) {
                        if (difference(bin * STEP, bearing) <= spread + STEP / 2) density[bin] += magnitude;
                    }
                }
            }
        }
        const blocked = density.map((value, bin) => {
            if (gapMode) return value > 0;
            if (value >= settings.histHigh) return true;
            if (value <= settings.histLow) return false;
            return Boolean(memory.blocked && memory.blocked[bin]);
        });
        return {density, blocked};
    }

    function recoveryStep(current, next, obstacles, settings, dt = 0.1) {
        const speed = Math.max(Math.abs(current.v), Math.abs(next.v));
        const padded = {...settings, margin: settings.margin + speed * dt};
        return nav.cost(next.x, next.y, obstacles, padded) < 1 &&
            nav.cost(next.x, next.y, obstacles, settings) <= nav.cost(current.x, current.y, obstacles, settings) + 1e-6 &&
            Math.abs(next.v) <= Math.max(0.15, Math.abs(current.v)) + 1e-9;
    }

    function recoveryBrake(state, obstacles, settings) {
        let current = state;
        for (let i = 0; i < 30; i++) {
            const next = nav.advance(current, 0, 0);
            if (!recoveryStep(current, next, obstacles, settings)) return false;
            current = next;
            if (Math.abs(current.v) < 0.001 && Math.abs(current.w) < 0.001) return true;
        }
        return false;
    }

    function rollout(state, command, obstacles, settings, headingTarget = null, recovering = false) {
        const path = [state];
        let current = state;
        let first = command;
        let cost = 0;
        for (let i = 0; i < Math.round(settings.reactiveHorizon / 0.1); i++) {
            let w = command.w;
            if (headingTarget !== null) {
                const travel = current.heading + (command.v < 0 ? Math.PI : 0);
                w = clamp(settings.steerGain * angle(headingTarget - travel), -1.5, 1.5);
            }
            if (i === 0) first = {v: command.v, w};
            const next = nav.advance(current, command.v, w);
            const padding = Math.max(Math.abs(current.v), Math.abs(next.v)) * 0.1;
            const allowed = recovering ?
                recoveryStep(current, next, obstacles, settings) && recoveryBrake(next, obstacles, settings) :
                nav.admissible(next, obstacles, settings, padding) && nav.canBrake(next, obstacles, settings);
            if (!allowed) return null;
            cost += nav.cost(next.x, next.y, obstacles, settings);
            current = next;
            path.push(current);
        }
        return {command: first, path, cost: cost / (path.length - 1)};
    }

    function poseAt(path, seconds) {
        const sample = clamp(seconds / 0.1, 0, path.length - 1);
        const index = Math.min(Math.floor(sample), path.length - 2);
        const fraction = sample - index;
        const a = path[index];
        const b = path[index + 1];
        return {x: a.x + fraction * (b.x - a.x), y: a.y + fraction * (b.y - a.y),
            heading: a.heading + fraction * angle(b.heading - a.heading)};
    }

    function requestedPath(state, intent, horizon) {
        // Human intent is an ideal constant-velocity arc, independent of measured
        // velocity and acceleration. Only DWA candidates use the dynamic model.
        const path = [];
        for (let i = 0; i <= Math.round(horizon / 0.1); i++) {
            const time = i * 0.1;
            const heading = state.heading + intent.w * time;
            let x = state.x + intent.v * time * Math.cos(state.heading);
            let y = state.y + intent.v * time * Math.sin(state.heading);
            if (Math.abs(intent.w) > 1e-9) {
                x = state.x + intent.v / intent.w * (Math.sin(heading) - Math.sin(state.heading));
                y = state.y + intent.v / intent.w * (Math.cos(state.heading) - Math.cos(heading));
            }
            path.push({x, y, heading: angle(heading), v: intent.v, w: intent.w});
        }
        return path;
    }

    function velocitySamples(low, high, count, requested, current) {
        if (low > high) return [];
        const samples = [];
        for (let i = 0; i < count; i++) samples.push(clamp(low + (high - low) * i / (count - 1), low, high));
        // Ensure the grid cannot miss the reachable human command or current velocity.
        samples.push(clamp(requested, low, high), clamp(current, low, high));
        return [...new Set(samples)];
    }

    function dwaScore(candidate, requestedPose, intent, state, settings) {
        const projectedPose = poseAt(candidate.path, settings.dwaLookahead);
        const positionError = Math.hypot(projectedPose.x - requestedPose.x, projectedPose.y - requestedPose.y);
        const headingError = difference(projectedPose.heading, requestedPose.heading);
        const command = candidate.command;
        const terms = {
            position: settings.dwaPositionWeight * positionError ** 2,
            heading: settings.dwaHeadingWeight * headingError ** 2,
            speed: settings.dwaSpeedWeight * Math.abs(intent.v - command.v),
            cost: settings.dwaCostWeight * candidate.cost,
            turn: settings.dwaTurnWeight * Math.abs(intent.w - command.w),
            smooth: settings.dwaSmoothWeight * Math.abs(state.w - command.w)
        };
        const score = terms.position + terms.heading + terms.speed + terms.cost + terms.turn + terms.smooth;
        return {score, terms, projectedPose, requestedPose, positionError, headingError};
    }

    function choose(method, state, intent, obstacles, settings, memory = {}) {
        const stopped = {command: {v: 0, w: 0}, path: [], memory, blocked: [], selected: null,
            status: "No admissible reactive motion; braking", recovering: false};
        if (method === "dwa") {
            if (nav.cost(state.x, state.y, obstacles, settings) >= 1) {
                return {...stopped, status: "DWA: current footprint is in hard inflation or outside map"};
            }
            stopped.recovering = !nav.admissible(state, obstacles, settings) || !nav.canBrake(state, obstacles, settings);
            if (stopped.recovering && !recoveryBrake(state, obstacles, settings)) return stopped;
        }
        if (intent.v === 0 && intent.w === 0) return {...stopped, memory: {}, status: "Command released; braking"};
        if (intent.v === 0) {
            const command = method === "dwa" ? {v: 0, w: clamp(intent.w, -settings.dwaMaxTurn, settings.dwaMaxTurn)} : intent;
            const result = rollout(state, command, obstacles, settings, null, stopped.recovering);
            return result ? {...stopped, ...result, status: "Human rotation"} : stopped;
        }
        const travel = state.heading + (intent.v < 0 ? Math.PI : 0);
        const wanted = travel + intent.w * 0.75;
        let best = null;
        let bestScore = Infinity;
        let hist = {blocked: [], density: []};
        let selected = null;
        if (method === "dwa") {
            const reference = requestedPath(state, intent, settings.reactiveHorizon);
            const requestedPose = poseAt(reference, settings.dwaLookahead);
            // Velocity samples reachable in one 0.1 s control period.
            const requestedSpeed = stopped.recovering ? clamp(intent.v, -0.15, 0.15) : intent.v;
            const low = Math.max(Math.min(0, requestedSpeed), state.v - (state.v > 0 ? 0.08 : 0.06));
            const high = Math.min(Math.max(0, requestedSpeed), state.v + (state.v < 0 ? 0.08 : 0.06));
            const turnLow = Math.max(-settings.dwaMaxTurn, state.w - 0.2);
            const turnHigh = Math.min(settings.dwaMaxTurn, state.w + 0.2);
            const speeds = velocitySamples(low, high, settings.dwaLinearSamples, requestedSpeed, state.v);
            const turns = velocitySamples(turnLow, turnHigh, settings.dwaAngularSamples, intent.w, state.w);
            for (const v of speeds) {
                for (const w of turns) {
                    const turn = Math.abs(state.v) <= 0.02 && Math.abs(v) <= 0.02 ? intent.w : w;
                    const candidate = rollout(state, {v, w: turn}, obstacles, settings, null, stopped.recovering);
                    if (!candidate) continue;
                    const diagnostics = dwaScore(candidate, requestedPose, intent, state, settings);
                    if (diagnostics.score < bestScore) {
                        best = {...candidate, diagnostics};
                        bestScore = diagnostics.score;
                    }
                }
            }
        } else {
            hist = histogram(state, intent, obstacles, settings, memory, method === "gap");
            const openings = valleys(hist.blocked);
            const candidates = [];
            for (const opening of openings) {
                const middle = (opening.start + (opening.count - 1) / 2) * STEP;
                if (opening.count === BINS) {
                    candidates.push(wanted);
                    continue;
                }
                if (method === "gap") {
                    candidates.push(middle); // Widest visible opening wins, with a target bias.
                } else if (opening.count < 12) {
                    candidates.push(middle);
                } else {
                    const lo = opening.start * STEP + 2 * STEP;
                    const hi = (opening.start + opening.count - 1) * STEP - 2 * STEP;
                    candidates.push(lo, hi, clamp(middle + angle(wanted - middle), lo, hi));
                    if (memory.direction !== undefined) candidates.push(clamp(middle + angle(memory.direction - middle), lo, hi));
                }
            }
            for (const direction of candidates) {
                // Do not introduce autonomous backwards motion or an in-place turn.
                if (difference(direction, travel) > Math.PI * 0.75) continue;
                for (const scale of [1, 0.65, 0.3]) {
                    const v = intent.v * scale * Math.max(0.2, Math.cos(difference(direction, travel)));
                    const candidate = rollout(state, {v, w: 0}, obstacles, settings, direction);
                    if (!candidate) continue;
                    let score = 5 * difference(direction, wanted) + 2 * difference(direction, travel) +
                        2 * difference(direction, memory.direction === undefined ? travel : memory.direction) +
                        3 * Math.abs(intent.v - v) + candidate.cost;
                    if (method === "gap") {
                        const opening = openings.find(o => difference(direction, (o.start + (o.count - 1) / 2) * STEP) < STEP);
                        score -= opening ? opening.count * STEP * 2 : 0;
                    }
                    if (score < bestScore) { best = candidate; bestScore = score; selected = direction; }
                }
            }
        }
        const nextMemory = {blocked: hist.blocked, direction: selected === null ? memory.direction : angle(selected)};
        return {...stopped, ...(best || {}), ...hist, selected, memory: nextMemory,
            status: best ? (stopped.recovering ? "DWA: slow soft-cost recovery (non-increasing cost)" :
                `${method.toUpperCase()}: direct velocity assistance`) : stopped.status};
    }

    const api = {choose, valleys, histogram, poseAt, dwaScore, requestedPath, recoveryStep, recoveryBrake};
    if (typeof module !== "undefined") module.exports = api;
    else root.Reactive = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
