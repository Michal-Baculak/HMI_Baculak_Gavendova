"use strict";
// Startup smoke check using actual HTML defaults and a minimal canvas/DOM stub.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");
const html = fs.readFileSync(path.join(__dirname, "index.html"), "utf8");
const elements = {};
for (const match of html.matchAll(/<input\b([^>]+)>/g)) {
    const attributes = Object.fromEntries([...match[1].matchAll(/(\w+)="([^"]*)"/g)].map(a => [a[1], a[2]]));
    elements[attributes.id] = {
        value: attributes.value,
        get valueAsNumber() { return Number(this.value); },
        checkValidity() {
            const value = this.valueAsNumber;
            const min = attributes.min === undefined ? -Infinity : Number(attributes.min);
            const max = attributes.max === undefined ? Infinity : Number(attributes.max);
            const base = attributes.min ?? attributes.value ?? 0;
            const steps = (value - Number(base)) / Number(attributes.step || 1);
            return value >= min && value <= max && Math.abs(steps - Math.round(steps)) < 1e-7;
        },
        addEventListener() {}
    };
}
const queued = [];
let interval;
let drawn = 0;
const context = new Proxy({}, {get: () => () => { drawn++; }});
elements.map = {width: 1080, height: 720, getContext: () => context, addEventListener() {}};
elements.scene = {value: "wall", addEventListener() {}};
elements.status = {};
elements.reset = {};
elements.replan = {};
elements.play = {};
elements.step = {};
elements.stop = {};
const sandbox = {
    Navigation: require("../shared/planner.js"), Simulation: require("./simulation.js"), performance,
    setTimeout: callback => queued.push(callback), clearTimeout() {},
    setInterval: callback => { interval = callback; },
    document: {getElementById: id => elements[id], querySelectorAll: () => []}
};
vm.createContext(sandbox);
vm.runInContext(fs.readFileSync(path.join(__dirname, "../shared/view.js"), "utf8"), sandbox);
vm.runInContext(fs.readFileSync(path.join(__dirname, "demo.js"), "utf8"), sandbox);
function flushPlanning() {
    while (queued.length) queued.shift()();
}
flushPlanning();
assert.match(elements.status.textContent, /Tracking trajectory/);
assert(drawn > 100, "Map drawing must run on startup.");
elements.play.onclick();
assert.equal(elements.play.textContent, "Pause");
for (let i = 0; i < 8; i++) { interval(); flushPlanning(); }
assert(vm.runInContext("state.x > 2.3 && ticks === 8", sandbox));
elements.play.onclick();
const pausedX = vm.runInContext("state.x", sandbox);
interval();
assert.equal(vm.runInContext("state.x", sandbox), pausedX);
elements.step.onclick();
flushPlanning();
assert.equal(vm.runInContext("ticks", sandbox), 9);
elements.stop.onclick();
flushPlanning();
assert.equal(elements.speed.value, 0);
assert.equal(elements.turn.value, 0);
elements.reset.onclick();
flushPlanning();
assert(vm.runInContext("ticks === 0 && state.x === 2 && !running", sandbox));
// A later edit must supersede an earlier queued planning request.
elements.speed.value = "0.5";
elements.replan.onclick();
elements.speed.value = "0.2";
elements.replan.onclick();
flushPlanning();
assert(vm.runInContext("settings.speed === 0.2 && !busy", sandbox));
console.log("Simulation UI startup, playback, pause, stepping, reset, release, and stale-result checks passed.");
