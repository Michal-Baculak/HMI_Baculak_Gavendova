"use strict";
const assert = require("node:assert/strict");
const reactive = require("./reactive.js");
const nav = require("../shared/planner.js");
const plant = require("../trajectory-simulation/simulation.js").plant;
const settings = {radius: 0.22, margin: 0.08, inflation: 1, decay: 3,
    slowCost: 0.8, fastCost: 0.15, range: 3, reactiveHorizon: 1.5,
    steerGain: 2, histLow: 0.02, histHigh: 0.04,
    dwaLookahead: 1, dwaPositionWeight: 4, dwaHeadingWeight: 0.35,
    dwaSpeedWeight: 8, dwaCostWeight: 0.5, dwaTurnWeight: 0.05, dwaSmoothWeight: 0.2,
    dwaLinearSamples: 5, dwaAngularSamples: 13, dwaMaxTurn: 1.5};
const initial = {x: 2, y: 4, heading: 0, v: 0, w: 0};
const intent = {v: 0.65, w: 0};
const wall = [{x: 5.5, y: 1.8, w: 0.35, h: 4.4}];
assert.equal(reactive.valleys(Array(72).fill(true)).length, 0);
assert.equal(reactive.valleys(Array(72).fill(false))[0].count, 72);
const wrapped = Array(72).fill(true);
wrapped[71] = false; wrapped[0] = false;
assert.equal(reactive.valleys(wrapped)[0].count, 2);
// Requested motion is purely kinematic; measured velocity must not alter the arc.
const idealState = {x: 0, y: 0, heading: 0, v: 0, w: 0};
const idealIntent = {v: 1, w: 0.5};
const ideal = reactive.requestedPath(idealState, idealIntent, 2);
assert.deepEqual(ideal, reactive.requestedPath({...idealState, v: -0.8, w: -1}, idealIntent, 2));
assert(Math.abs(ideal[20].x - 2 * Math.sin(1)) < 1e-12);
assert(Math.abs(ideal[20].y - 2 * (1 - Math.cos(1))) < 1e-12);
assert.equal(ideal[0].v, 1);
assert.equal(reactive.requestedPath(idealState, {v: 1, w: 0}, 2)[20].x, 2);
// Curved joystick intent: a larger future-position weight should pull the selected
// command toward the requested arc, even against a competing smoothing penalty.
const moving = {...initial, x: 6, v: 0.5};
const curved = {v: 0.5, w: 0.6};
const smoothing = {...settings, dwaPositionWeight: 0, dwaHeadingWeight: 0,
    dwaCostWeight: 0, dwaTurnWeight: 0, dwaSmoothWeight: 1};
const smoothChoice = reactive.choose("dwa", moving, curved, [], smoothing);
const closeChoice = reactive.choose("dwa", moving, curved, [], {...smoothing, dwaPositionWeight: 1000});
assert(closeChoice.diagnostics.positionError < smoothChoice.diagnostics.positionError,
    "Increasing projected-position weight must favor a closer requested pose");
assert(closeChoice.command.w > smoothChoice.command.w);
const headingChoice = reactive.choose("dwa", moving, curved, [], {...smoothing, dwaHeadingWeight: 100});
assert(headingChoice.diagnostics.headingError < smoothChoice.diagnostics.headingError);
// A fractional lookahead is supported and angle interpolation takes the short arc.
const fractional = reactive.choose("dwa", moving, curved, [], {...settings, dwaLookahead: 0.75});
assert(Number.isFinite(fractional.diagnostics.score));
const wrappedPose = reactive.poseAt([{x: 0, y: 0, heading: 3.1}, {x: 1, y: 2, heading: -3.1}], 0.05);
assert.equal(wrappedPose.x, 0.5);
assert.equal(wrappedPose.y, 1);
assert(Math.abs(wrappedPose.heading - Math.PI) < 1e-9);
// The exact reachable joystick command is added even when the uniform grid misses it.
const turnOnlyScore = {...settings, dwaPositionWeight: 0, dwaHeadingWeight: 0,
    dwaSpeedWeight: 0, dwaCostWeight: 0, dwaTurnWeight: 1, dwaSmoothWeight: 0};
const exact = reactive.choose("dwa", moving, {v: 0.5, w: 0.11}, [], turnOnlyScore);
assert.equal(exact.command.w, 0.11);
const limited = reactive.choose("dwa", moving, curved, [], {...turnOnlyScore, dwaMaxTurn: 0.1});
assert(limited.command.w <= 0.1 && limited.command.w >= -0.1);
// Arbitrarily high preference weights must never admit a colliding trajectory.
const unsafeIntent = reactive.choose("dwa", {...initial, x: 4.4, v: 0.3}, intent, wall,
    {...settings, dwaPositionWeight: 100000, dwaHeadingWeight: 100000});
for (const point of unsafeIntent.path.slice(1)) assert(nav.admissible(point, wall, settings));
const nearWall = {...initial, x: 5.15};
assert(!nav.admissible(nearWall, wall, settings), "Recovery starts beyond soft tolerance");
const retreat = reactive.choose("dwa", nearWall, {v: -0.65, w: 0}, wall, settings);
assert(retreat.recovering && retreat.command.v < 0 && Math.abs(retreat.command.v) <= 0.15);
const approach = reactive.choose("dwa", nearWall, {v: 0.65, w: 0}, wall, settings);
assert.equal(approach.command.v, 0, "Recovery cannot approach the wall");
const rotation = reactive.choose("dwa", nearWall, {v: 0, w: 0.5}, wall, settings);
assert(rotation.path.length > 0 && rotation.command.w === 0.5);
const hard = reactive.choose("dwa", {...nearWall, x: 5.3}, {v: -0.65, w: 0}, wall, settings);
assert.equal(hard.path.length, 0);
assert.match(hard.status, /hard inflation/);
let recoveringState = nearWall;
let normalAgain = false;
for (let i = 0; i < 40; i++) {
    const result = reactive.choose("dwa", recoveringState, {v: -0.65, w: 0}, wall, settings);
    assert(result.path.length > 0);
    const next = plant(recoveringState, result.command, 0.85);
    if (result.recovering) {
        assert(reactive.recoveryStep(recoveringState, next, wall, settings));
        assert(reactive.recoveryBrake(next, wall, settings));
    }
    assert(nav.cost(next.x, next.y, wall, settings) <= nav.cost(recoveringState.x, recoveringState.y, wall, settings) + 1e-6);
    normalAgain = normalAgain || !result.recovering;
    recoveringState = next;
}
assert(normalAgain && recoveringState.x < 4.8, "Recovery must restore ordinary control");
for (const method of ["vfh", "gap", "dwa"]) {
    let state = {...initial};
    let memory = {};
    const timings = [];
    let deviation = 0;
    let progress = 0;
    let stops = 0;
    const free = reactive.choose(method, state, intent, [], settings);
    assert(free.command.v > 0, method + " must advance in free space");
    const reverse = reactive.choose(method, {...initial, x: 6, v: 0}, {v: -0.5, w: 0}, [], settings);
    assert(reverse.command.v < 0, method + " must respect reverse intent");
    const stop = reactive.choose(method, state, {v: 0, w: 0}, wall, settings);
    assert.equal(stop.command.v, 0);
    assert.equal(stop.command.w, 0);
    for (let tick = 0; tick < 150; tick++) {
        const start = performance.now();
        const result = reactive.choose(method, state, intent, wall, settings, memory);
        timings.push(performance.now() - start);
        memory = result.memory;
        assert(result.command.v >= 0 && result.command.v <= intent.v + 1e-9);
        for (const point of result.path.slice(1)) assert(nav.admissible(point, wall, settings));
        let next = plant(state, result.command, 0.85);
        const padding = Math.max(Math.abs(state.v), Math.abs(next.v)) * 0.1;
        if (!nav.admissible(next, wall, settings, padding) || !nav.canBrake(next, wall, settings)) {
            next = nav.advance(state, 0, 0);
            stops++;
        }
        assert(nav.clearance(next.x, next.y, wall) > settings.radius + settings.margin,
            method + " collided in closed-loop wall approach");
        state = next;
        deviation = Math.max(deviation, Math.abs(state.y - 4));
        progress = Math.max(progress, state.x - initial.x);
    }
    assert(progress > 1, method + " must make forward progress");
    assert(deviation > 0.3, method + " must steer away rather than only stop at the wall");
    timings.sort((a, b) => a - b);
    console.log(`${method}: median ${timings[75].toFixed(2)} ms, p95 ${timings[142].toFixed(2)} ms, deviation ${deviation.toFixed(2)} m, guard brakes ${stops}`);
}
// Hysteresis preserves the previous classification in the threshold band.
const dense = reactive.histogram({...initial, x: 4}, intent, wall, settings, {}, false);
const bin = dense.density.findIndex(d => d > 0);
assert(bin >= 0);
const value = dense.density[bin];
const band = {...settings, histLow: value / 2, histHigh: value * 2};
assert.equal(reactive.histogram({...initial, x: 4}, intent, wall, band, {blocked: Array(72).fill(true)}, false).blocked[bin], true);
assert.equal(reactive.histogram({...initial, x: 4}, intent, wall, band, {blocked: Array(72).fill(false)}, false).blocked[bin], false);
console.log("Reactive valleys, reverse/stop intent, hysteresis and closed-loop collision checks passed.");
