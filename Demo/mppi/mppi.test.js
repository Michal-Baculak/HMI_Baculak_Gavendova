"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const mppi = require("./mppi.js");
const nav = require("../shared/planner.js");
const recovery = require("../joystick-assist/reactive.js");
const plant = require("../trajectory-simulation/simulation.js").plant;
const html = fs.readFileSync(path.join(__dirname, "../joystick-assist/index.html"), "utf8");
const settings = {};
for (const match of html.matchAll(/<input\b([^>]+)>/g)) {
    const a = Object.fromEntries([...match[1].matchAll(/(\w+)="([^"]*)"/g)].map(v => [v[1], v[2]]));
    if (a.type === "number") settings[a.id] = Number(a.value);
}
settings.mppiBudget = 100000; // Deterministic algorithm checks, independent of machine speed.
const initial = {x: 2, y: 4, heading: 0, v: 0, w: 0};
const intent = {v: 0.65, w: 0};
const wall = [{x: 5.5, y: 1.8, w: 0.35, h: 4.4}];
const open = mppi.choose(initial, intent, [], settings);
assert(open.command.v > 0 && open.path.length === 31);
assert.deepEqual(open.command, open.memory.sequence[0], "Send the first sequence target, not predicted measured velocity");
assert(open.stats.valid > 0 && open.stats.effectiveSamples >= 1);
assert(new Set(open.memory.sequence.map(p => p.w.toFixed(6))).size > 1, "MPPI optimizes varying controls");
assert.deepEqual(open.command, mppi.choose(initial, intent, [], settings).command, "Fixed-seed runs must repeat");
assert.deepEqual(open.path, mppi.choose(initial, intent, [], settings).path);
const limitedBudget = mppi.choose(initial, intent, [], {...settings, mppiBudget: 0});
assert(limitedBudget.stats.budgetHit && limitedBudget.stats.evaluated === 3,
    "Sampling budget must stop extra rollouts while retaining mandatory seeds");
assert(limitedBudget.path.length > 0);
const released = mppi.choose(initial, {v: 0, w: 0}, wall, settings, open.memory);
assert.deepEqual(released.command, {v: 0, w: 0});
assert.deepEqual(released.memory, {});
const reverse = mppi.choose({...initial, x: 6}, {v: -0.65, w: 0}, [], settings, open.memory);
assert(reverse.command.v < 0, "Reverse intent resets forward warm start");
const rotate = mppi.choose(initial, {v: 0, w: 0.5}, [], settings);
assert(rotate.path.length > 0 && rotate.command.w > 0);
assert(rotate.path.every(p => p.x === initial.x && p.y === initial.y));
const staleTranslation = {sequence: open.memory.sequence.map(() => ({v: 0.1, w: 0})),
    intent: {v: 0.1, w: 0.4}, seed: 7};
const rotateAfterMoving = mppi.choose(initial, {v: 0, w: 0.5}, [], settings, staleTranslation);
assert(rotateAfterMoving.path.every(p => p.x === initial.x && p.y === initial.y),
    "A compatible warm start must not revive old translation for a rotation-only command");
const hard = mppi.choose({...initial, x: 5.3}, {v: -0.65, w: 0}, wall, settings);
assert.equal(hard.path.length, 0);
const retreat = mppi.choose({...initial, x: 5.15}, {v: -0.65, w: 0}, wall, settings);
assert(retreat.recovering && retreat.command.v < 0 && Math.abs(retreat.command.v) <= 0.15);
let state = {...initial};
let memory = {};
let deviation = 0;
let progress = 0;
let fallback = 0;
const timings = [];
const loopSettings = {...settings, mppiSamples: 128};
for (let tick = 0; tick < 100; tick++) {
    const started = performance.now();
    const result = mppi.choose(state, intent, wall, loopSettings, memory);
    timings.push(performance.now() - started);
    memory = result.memory;
    fallback += result.stats.fallback;
    assert(result.command.v >= 0 && result.command.v <= intent.v + 1e-9);
    for (const point of result.path.slice(1)) {
        assert(nav.admissible(point, wall, settings), "Selected sequence, including weighted mean, must be safe");
        assert(nav.canBrake(point, wall, settings));
    }
    let next = plant(state, result.command, 0.85);
    const padding = Math.max(Math.abs(state.v), Math.abs(next.v)) * 0.1;
    const safe = result.recovering ? recovery.recoveryStep(state, next, wall, settings) && recovery.recoveryBrake(next, wall, settings) :
        nav.admissible(next, wall, settings, padding) && nav.canBrake(next, wall, settings);
    if (!safe) next = nav.advance(state, 0, 0);
    assert(nav.clearance(next.x, next.y, wall) > settings.radius + settings.margin);
    state = next;
    deviation = Math.max(deviation, Math.abs(state.y - 4));
    progress = Math.max(progress, state.x - 2);
}
timings.sort((a, b) => a - b);
console.log(`MPPI: median ${timings[50].toFixed(1)} ms, p95 ${timings[95].toFixed(1)} ms; deviation ${deviation.toFixed(2)} m, progress ${progress.toFixed(2)} m, unsafe-mean fallbacks ${fallback}`);
assert(progress > 1 && deviation > 0.3, "MPPI must steer away from wall and make progress");
assert(fallback > 0, "Closed-loop test must exercise rejection of unsafe weighted averages");
console.log("MPPI seed replay, release, reverse, rotation, recovery and closed-loop safety checks passed.");
