"use strict";
const assert = require("node:assert/strict");
const nav = require("../shared/planner.js");
const sim = require("./simulation.js");
const settings = {radius: 0.22, margin: 0.08, inflation: 1, decay: 3,
    slowCost: 0.8, fastCost: 0.15, horizon: 7, speed: 0.65, turn: 0};
const wall = [{x: 5.5, y: 1.8, w: 0.35, h: 4.4}];
let state = {x: 2, y: 4, heading: 0, v: 0.65, w: 0};
let maximumError = 0;
let maximumDeviation = 0;
for (let cycle = 0; cycle < 24; cycle++) {
    const result = nav.plan(state, wall, settings);
    for (let step = 0; step < 5; step++) {
        const point = result.path[step];
        const next = result.path[step + 1];
        const target = next ? {...point, nextV: next.v, nextW: next.w} : null;
        const executed = sim.execute(state, target, wall, settings, 0.85);
        assert(!executed.blocked, "Safe continuation should remain available.");
        state = executed.state;
        assert(nav.admissible(state, wall, settings));
        assert(nav.canBrake(state, wall, settings));
        if (next) maximumError = Math.max(maximumError, Math.hypot(state.x - next.x, state.y - next.y));
        maximumDeviation = Math.max(maximumDeviation, Math.abs(state.y - 4));
    }
}
assert(maximumDeviation > 1, "Closed-loop robot should turn alongside the wall.");
assert(maximumError < 0.15, "Feedback should keep tracking error bounded.");
const released = {...settings, speed: 0, turn: 0};
for (let i = 0; i < 20; i++) {
    const stopped = sim.execute(state, null, wall, released, 0.85);
    assert(!stopped.blocked);
    state = stopped.state;
}
assert.equal(state.v, 0);
assert.equal(state.w, 0);
const invalid = {x: 5.6, y: 4, heading: 0, v: 0, w: 0};
assert(sim.execute(invalid, null, wall, settings, 0.85).blocked);
console.log("Closed-loop wall avoidance, tracking, release, and invalid-state checks passed.");
console.log({maximumError, maximumDeviation, finalState: state});
