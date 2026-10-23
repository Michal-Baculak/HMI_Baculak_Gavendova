"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");
const html = fs.readFileSync(path.join(__dirname, "index.html"), "utf8");
const elements = {};
const numbers = [];
for (const match of html.matchAll(/\bid="([^"]+)"/g)) elements[match[1]] = {};
for (const match of html.matchAll(/<input\b([^>]+)>/g)) {
    const a = Object.fromEntries([...match[1].matchAll(/(\w+)="([^"]*)"/g)].map(v => [v[1], v[2]]));
    const element = elements[a.id];
    element.id = a.id;
    element.value = a.value;
    element.checked = match[1].includes("checked");
    Object.defineProperty(element, "valueAsNumber", {get() { return Number(this.value); }});
    element.checkValidity = () => Number.isFinite(element.valueAsNumber) &&
        element.valueAsNumber >= Number(a.min) && element.valueAsNumber <= Number(a.max);
    if (a.type === "number") numbers.push(element);
}
let draws = 0;
const ctx = new Proxy({}, {get: () => () => { draws++; }});
function canvas() {
    const listeners = {};
    return {width: 1080, height: 720, getContext: () => ctx, listeners,
        getBoundingClientRect: () => ({left: 0, top: 0, width: 240, height: 240}),
        setPointerCapture() {}, addEventListener(name, fn) { listeners[name] = fn; }};
}
elements.map = canvas();
elements.stick = canvas();
elements.scene.value = "wall";
elements.method.value = "beam";
const windowEvents = {};
const queued = [];
let interval;
let worker;
class FakeWorker {
    constructor() { worker = this; }
    postMessage(request) { this.request = request; }
    terminate() {}
}
const sandbox = {
    Navigation: require("../shared/planner.js"), Simulation: require("../trajectory-simulation/simulation.js"),
    AssistControl: require("./control.js"), performance, Worker: FakeWorker,
    Reactive: require("./reactive.js"), URLSearchParams,
    MPPI: require("../mppi/mppi.js"),
    setInterval: fn => { interval = fn; }, setTimeout: fn => queued.push(fn),
    window: {location: {search: ""}, addEventListener: (name, fn) => { windowEvents[name] = fn; }},
    document: {getElementById: id => elements[id], querySelectorAll: () => numbers,
        createElement: canvas, addEventListener() {}}
};
vm.createContext(sandbox);
for (const file of ["../shared/view.js", "demo.js"]) {
    vm.runInContext(fs.readFileSync(path.join(__dirname, file), "utf8"), sandbox);
}
assert(draws > 100, "Draw a visible costmap on startup");
elements.stick.onpointerdown({pointerId: 1, clientX: 120, clientY: 32});
interval();
assert(worker.request.intent.v > 0.6);
const request = worker.request;
// Motion/control clock must keep ticking while a worker request is outstanding.
interval(); interval();
assert(vm.runInContext("time > 0.29 && busy !== null", sandbox));
const result = sandbox.Navigation.plan(request.state, request.obstacles, request.settings);
worker.onmessage({data: {id: request.id, result, elapsed: 100}});
interval();
assert(vm.runInContext("plan && plan.request.start === 0 && state.x > 2", sandbox));
assert.match(elements.status.textContent, /Following safe trajectory/);
// Release is immediate and an outstanding result cannot revive the old command.
interval();
const old = worker.request;
windowEvents.blur();
assert(vm.runInContext("intent.v === 0 && plan === null", sandbox));
worker.onmessage({data: {id: old.id, result, elapsed: 100}});
interval();
assert(vm.runInContext("plan === null && command.v === 0", sandbox));
// Excessively delayed plans expire from their snapshot, not from delivery time.
elements.delay.value = "1";
elements.delay.onchange();
elements.stick.onpointerdown({pointerId: 2, clientX: 120, clientY: 32});
interval();
worker.onmessage({data: {id: worker.request.id, result, elapsed: 100}});
for (let i = 0; i < 12; i++) interval();
assert(vm.runInContext("plan === null && command.v === 0", sandbox));
elements.reset.onclick();
assert(vm.runInContext("state.x === 2 && state.v === 0 && intent.v === 0", sandbox));
for (const method of ["vfh", "gap", "dwa", "mppi"]) {
    elements.method.value = method;
    elements.method.onchange();
    elements.stick.onpointerdown({pointerId: 3, clientX: 120, clientY: 32});
    interval();
    assert(vm.runInContext("reactive && command.v > 0 && plan === null", sandbox), method);
    assert.match(elements.methodInfo.textContent, method === "mppi" ? /MPPI optimizes/ : /Direct reactive/);
    if (method === "dwa") assert.match(elements.dwaMetrics.textContent, /pose error at \+1.00 s/);
    if (method === "mppi") {
        assert.match(elements.mppiMetrics.textContent, /feasible samples/);
        assert.equal(elements.mppiSettings.hidden, false);
    }
    elements.stick.listeners.pointerup({pointerId: 3});
    interval();
    assert(vm.runInContext("command.v === 0 && command.w === 0", sandbox));
    elements.reset.onclick();
}
elements.method.value = "dwa";
elements.reset.onclick();
vm.runInContext("state = {x: 5.15, y: 4, heading: 0, v: 0, w: 0}", sandbox);
elements.stick.onpointerdown({pointerId: 4, clientX: 120, clientY: 208});
interval();
assert(vm.runInContext("reactive.recovering && command.v < 0 && state.x < 5.15", sandbox),
    "Execution guard must let soft-cost recovery move away");
elements.stick.listeners.pointerup({pointerId: 4});
elements.reset.onclick();
elements.dwaLookahead.value = "2";
elements.dwaLookahead.onchange();
assert.match(elements.settingsError.textContent, /must not exceed/);
assert.equal(vm.runInContext("settings.dwaLookahead", sandbox), 1);
elements.dwaLookahead.value = "0.75";
elements.dwaPositionWeight.value = "12";
elements.dwaLookahead.onchange();
assert.equal(vm.runInContext("settings.dwaLookahead", sandbox), 0.75);
assert.equal(vm.runInContext("settings.dwaPositionWeight", sandbox), 12);
assert.equal(elements.settingsError.textContent, "");
elements.config.select = () => {};
elements.export.onclick();
assert.equal(JSON.parse(elements.config.value).dwaPositionWeight, 12);
assert.equal(JSON.parse(elements.config.value).dwaLookahead, 0.75);
console.log("UI costmap, joystick, concurrent clock, stale result, delay expiry and reset passed.");
