"use strict";
const canvas = document.getElementById("map");
const view = createNavigationView(canvas);
const scenes = {
    wall: [{x: 5.5, y: 1.8, w: 0.35, h: 4.4}],
    blocks: [{x: 4, y: 3, w: 0.9, h: 1.8}, {x: 7, y: 1, w: 1, h: 2}, {x: 7.5, y: 5, w: 1, h: 2}],
    door: [{x: 5.5, y: 0, w: 0.35, h: 3.45}, {x: 5.5, y: 4.55, w: 0.35, h: 3.45}]
};
const fieldNames = ["x", "y", "heading", "speed", "turn", "initialSpeed", "initialTurn", "radius", "margin", "inflation", "decay", "slowCost", "fastCost", "horizon"];

function readSettings() {
    const settings = {};
    for (const name of fieldNames) {
        const input = document.getElementById(name);
        if (!input.checkValidity() || !Number.isFinite(input.valueAsNumber)) throw new Error("Check parameter: " + name);
        settings[name] = input.valueAsNumber;
    }
    if (settings.fastCost > settings.slowCost) throw new Error("High-speed tolerance must not exceed low-speed tolerance.");
    return settings;
}

let settings;
let obstacles;
let state;
let trajectory = [];
let desired = [];
let trail = [];
let sample = 0;
let ticks = 0;
let running = false;
let busy = false;
let requestId = 0;
let worker = null;
let pendingRequest = null;
let elapsed = 0;
let message = "Ready";
let singleStep = false;
let response = 0.85;

function render() {
    if (!settings || !state) return;
    view.drawCostmap(obstacles, {...settings, initialSpeed: state.v});
    view.drawPath(trail, "#dc9cff", false, false);
    view.drawPath(desired, "#69bbff", true);
    view.drawPath(trajectory.slice(sample), "#68e6ba", false);
    view.drawRobot(state, settings);
    document.getElementById("play").textContent = running ? "Pause" : "Start";
    const tracking = trajectory[sample];
    const error = tracking ? Math.hypot(state.x - tracking.x, state.y - tracking.y) : 0;
    document.getElementById("status").textContent =
        `${busy ? "Planning…" : message} · simulation ${(ticks * 0.1).toFixed(1)} s · ` +
        `actual v ${state.v.toFixed(2)} m/s, ω ${state.w.toFixed(2)} rad/s · ` +
        `tracking error ${error.toFixed(3)} m · max cost ${Navigation.tolerance(state.v, settings).toFixed(2)} · plan ${elapsed.toFixed(0)} ms`;
}

function receivePlan(data) {
    if (data.id !== requestId) return;
    busy = false;
    pendingRequest = null;
    if (data.error) {
        trajectory = [];
        desired = [];
        running = false;
        singleStep = false;
        message = "Planner error: " + data.error;
    } else {
        trajectory = data.result.path;
        desired = data.result.desired;
        elapsed = data.elapsed;
        sample = 0;
        message = trajectory.length ? "Tracking trajectory" : "No plan; braking";
    }
    render();
    if (singleStep) {
        singleStep = false;
        tick();
    }
}

function fallbackPlan(request) {
    // Local-file browsers may prohibit workers. Keep the demo usable without a server.
    setTimeout(() => {
        if (request.id !== requestId) return;
        try {
            const start = performance.now();
            const result = Navigation.plan(request.state, request.obstacles, request.settings);
            receivePlan({id: request.id, result, elapsed: performance.now() - start});
        } catch (error) { receivePlan({id: request.id, error: error.message}); }
    }, 20);
}

function requestPlan() {
    busy = true;
    const request = {id: ++requestId, state: {...state}, obstacles, settings: {...settings}};
    pendingRequest = request;
    if (worker) worker.postMessage(request);
    else fallbackPlan(request);
    render();
}

try {
    worker = new Worker("planner-worker.js");
    worker.onmessage = event => receivePlan(event.data);
    worker.onerror = event => {
        event.preventDefault();
        worker.terminate();
        worker = null;
        if (pendingRequest) fallbackPlan(pendingRequest);
    };
} catch (_) { worker = null; }

function resetRun() {
    running = false;
    singleStep = false;
    try {
        settings = readSettings();
        const responseInput = document.getElementById("response");
        if (!responseInput.checkValidity()) throw new Error("Check motor response.");
        response = responseInput.valueAsNumber;
        obstacles = scenes[document.getElementById("scene").value];
        state = {x: settings.x, y: settings.y, heading: settings.heading * Math.PI / 180,
            v: settings.initialSpeed, w: settings.initialTurn};
        trajectory = [];
        desired = [];
        trail = [{...state}];
        sample = 0;
        ticks = 0;
        requestPlan();
    } catch (error) {
        ++requestId;
        busy = false;
        document.getElementById("status").textContent = error.message;
    }
}

function changeCommands() {
    try {
        const next = readSettings();
        const input = document.getElementById("response");
        if (!input.checkValidity()) throw new Error("Check motor response.");
        response = input.valueAsNumber;
        settings = next;
        // A released translation command means braking, not continuing the old plan.
        trajectory = [];
        requestPlan();
    } catch (error) {
        running = false;
        singleStep = false;
        ++requestId;
        busy = false;
        document.getElementById("status").textContent = error.message;
    }
}

function tick() {
    if (busy || !state) return;
    let target = null;
    if (trajectory[sample + 1]) {
        target = {...trajectory[sample], nextV: trajectory[sample + 1].v,
            nextW: trajectory[sample + 1].w};
    }
    const result = Simulation.execute(state, target, obstacles, settings, response);
    if (result.blocked) {
        running = false;
        message = "Paused: no safe simulated step. Adjust settings or reset the pose.";
        render();
        return;
    }
    state = result.state;
    trail.push({...state});
    if (trail.length > 3000) trail.shift();
    sample++;
    ticks++;
    message = result.braking ? "Safety braking" : "Tracking trajectory";
    if (sample >= 5 || result.braking) requestPlan();
    else render();
}

document.getElementById("play").onclick = () => {
    running = !running;
    singleStep = false;
    render();
};
document.getElementById("step").onclick = () => {
    running = false;
    if (busy) singleStep = true;
    else tick();
};
document.getElementById("reset").onclick = resetRun;
document.getElementById("replan").onclick = changeCommands;
document.getElementById("stop").onclick = () => {
    document.getElementById("speed").value = 0;
    document.getElementById("turn").value = 0;
    changeCommands();
};
const resetFields = new Set(["x", "y", "heading", "initialSpeed", "initialTurn", "scene"]);
for (const input of document.querySelectorAll("input, select")) {
    input.addEventListener("change", () => {
        if (resetFields.has(input.id)) resetRun();
        else changeCommands();
    });
}
canvas.addEventListener("pointerdown", event => {
    const bounds = canvas.getBoundingClientRect();
    const x = (event.clientX - bounds.left) / bounds.width * 12;
    const y = 8 - (event.clientY - bounds.top) / bounds.height * 8;
    if (event.shiftKey) {
        document.getElementById("x").value = state.x.toFixed(2);
        document.getElementById("y").value = state.y.toFixed(2);
        document.getElementById("heading").value = (Math.atan2(y - state.y, x - state.x) * 180 / Math.PI).toFixed(1);
    } else {
        document.getElementById("x").value = x.toFixed(2);
        document.getElementById("y").value = y.toFixed(2);
    }
    resetRun();
});
// Slow planning pauses simulated time instead of skipping physical integration steps.
setInterval(() => { if (running && !busy) tick(); }, 100);
resetRun();

