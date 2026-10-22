"use strict";
const assert = require("node:assert/strict");
const nav = require("../shared/planner.js");
const settings = {radius: 0.22, margin: 0.08, inflation: 1, decay: 3,
    slowCost: 0.8, fastCost: 0.15, horizon: 7, speed: 0.65, turn: 0};
const initial = {x: 2, y: 4, heading: 0, v: 0.65, w: 0};
assert(nav.tolerance(0, settings) > nav.tolerance(1, settings));
const wall = [{x: 5.5, y: 1.8, w: 0.35, h: 4.4}];
const nearWall = {x: 4.9, y: 4, heading: 0, v: 0, w: 0};
assert(nav.admissible(nearWall, wall, settings));
assert(!nav.admissible({...nearWall, v: 1}, wall, settings));
assert.equal(nav.cost(5.4, 4, wall, settings), 1);
const open = nav.plan(initial, [], settings);
assert(open.path.length > 60);
assert(Math.abs(open.path.at(-1).y - 4) < 0.05);
const result = nav.plan(initial, wall, settings);
assert(result.path.length > 60, result.status);
assert(result.desired.some(p => nav.cost(p.x, p.y, wall, settings) === 1));
assert(Math.max(...result.path.map(p => Math.abs(p.y - initial.y))) > 1);
assert(result.path.at(-1).v > 0.5, "Wall avoidance should retain forward motion.");
for (const point of result.path) {
    assert(nav.admissible(point, wall, settings));
    assert(nav.canBrake(point, wall, settings));
}
assert.equal(nav.plan({...initial, x: 5.6}, wall, settings).path.length, 0);
const rotation = nav.plan({...initial, v: 0}, [], {...settings, speed: 0, turn: 0.7});
assert(rotation.path.every(p => p.x === initial.x && p.y === initial.y));
console.log("Planner checks passed. Wall endpoint:", result.path.at(-1));
