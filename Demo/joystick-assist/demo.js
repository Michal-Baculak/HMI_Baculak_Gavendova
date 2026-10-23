"use strict";
const $ = id => document.getElementById(id);
const canvas = $("map");
const context = canvas.getContext("2d");
const view = createNavigationView(canvas);
const background = document.createElement("canvas");
background.width = canvas.width;
background.height = canvas.height;
const backgroundView = createNavigationView(background);
const scenes = {
    wall: [{x: 5.5, y: 1.8, w: 0.35, h: 4.4}],
    blocks: [{x: 4, y: 3, w: 0.9, h: 1.8}, {x: 7, y: 1, w: 1, h: 2}, {x: 7.5, y: 5, w: 1, h: 2}],
    door: [{x: 5.5, y: 0, w: 0.35, h: 3.45}, {x: 5.5, y: 4.55, w: 0.35, h: 3.45}]
};
let settings = {};
let obstacles = scenes.wall;
let state = {x: 2, y: 4, heading: 0, v: 0, w: 0};
let intent = {v: 0, w: 0};
let stick = {x: 0, y: 0};
let trail = [state];
let time = 0;
let epoch = 0;
let plan = null;
let busy = null;
let completed = null;
let lastRequest = -Infinity;
let worker = null;
let target = null;
let command = {v: 0, w: 0};
let feedback = null;
let message = "Hold the joystick to drive";
let elapsed = 0;
let backgroundKey = "";
let pointer = null;
let reactive = null;
let reactiveMemory = {};
const requestedMethod = new URLSearchParams(window.location.search).get("method");
if (["vfh", "gap", "dwa", "mppi", "beam"].includes(requestedMethod)) $("method").value = requestedMethod;

function invalidate() {
    epoch++;
    plan = null;
    completed = null;
    lastRequest = -Infinity;
    reactive = null;
    reactiveMemory = {};
}

function readSettings() {
    const next = {};
    for (const input of document.querySelectorAll("input[type=number]")) {
        if (!input.checkValidity() || !Number.isFinite(input.valueAsNumber)) {
            message = "Invalid parameter: " + input.id;
            return false;
        }
        next[input.id] = input.valueAsNumber;
    }
    if (next.fastCost > next.slowCost) {
        message = "High-speed cost tolerance must be at most the low-speed tolerance";
        return false;
    }
    if (next.histLow >= next.histHigh) {
        message = "VFH low threshold must be below the high threshold";
        return false;
    }
    if (next.dwaLookahead > next.reactiveHorizon) {
        message = "DWA pose lookahead must not exceed the reactive rollout horizon";
        return false;
    }
    if (next.mppiLookahead > next.mppiHorizon) {
        message = "MPPI pose lookahead must not exceed its prediction horizon";
        return false;
    }
    settings = next;
    backgroundKey = "";
    invalidate();
    return true;
}

function compatible(request) {
    return request.epoch === epoch && Math.abs(request.intent.v - intent.v) <= 0.15 &&
        Math.abs(request.intent.w - intent.w) <= 0.4 && request.intent.v * intent.v >= 0;
}

function receive(data) {
    if (!busy || data.id !== busy.id) return;
    const request = busy;
    busy = null;
    elapsed = data.elapsed || 0;
    if (!compatible(request)) return;
    if (data.error) {
        plan = null;
        message = "Planning failed: " + data.error;
        return;
    }
    completed = {request, result: data.result, readyAt: time + request.delay};
}

function fallback(request) {
    setTimeout(() => {
        const start = performance.now();
        try {
            receive({id: request.id, result: Navigation.plan(request.state, request.obstacles, request.settings),
                elapsed: performance.now() - start});
        } catch (error) { receive({id: request.id, error: error.message}); }
    }, 0);
}

try {
    worker = new Worker("../trajectory-simulation/planner-worker.js");
    worker.onmessage = event => receive(event.data);
    worker.onerror = event => {
        event.preventDefault();
        worker.terminate();
        worker = null;
        $("engine").textContent = "Local-file fallback: main-thread search pauses playback. Serve Demo over HTTP for concurrent planning.";
        if (busy) fallback(busy);
    };
} catch (_) { worker = null; }
$("engine").textContent = worker ?
    "Worker planning: motion continues during search; plans retain their original simulation timestamp. Physics step: 0.1 s." :
    "Main-thread search pauses playback. Serve Demo over HTTP for concurrent planning. Physics step: 0.1 s.";

let requestId = 0;
function requestPlan() {
    if (busy || completed || time - lastRequest < settings.interval) return;
    if (intent.v === 0 && intent.w === 0) return;
    lastRequest = time;
    busy = {id: ++requestId, epoch, state: {...state}, intent: {...intent}, start: time,
        delay: settings.delay, obstacles, settings: {...settings, speed: intent.v, turn: intent.w}};
    if (worker) worker.postMessage(busy);
    else fallback(busy);
}

function tick() {
    intent = {v: -stick.y * settings.maxSpeed, w: -stick.x * settings.maxTurn};
    target = null;
    feedback = null;
    if (completed && time >= completed.readyAt) {
        const ready = completed;
        completed = null;
        if (compatible(ready.request)) {
            plan = {path: ready.result.path, request: ready.request};
            message = ready.result.status;
        }
    }
    command = {...intent};
    reactive = null;
    if ($("assist").checked && $("method").value !== "beam") {
        const started = performance.now();
        reactive = $("method").value === "mppi" ? MPPI.choose(state, intent, obstacles, settings, reactiveMemory) :
            Reactive.choose($("method").value, state, intent, obstacles, settings, reactiveMemory);
        elapsed = performance.now() - started;
        reactiveMemory = reactive.memory;
        command = reactive.command;
        message = reactive.status;
    } else if ($("assist").checked) {
        if (plan && (!compatible(plan.request) || time - plan.request.start > settings.maxAge)) plan = null;
        if (plan) target = AssistControl.sample(plan.path, time - plan.request.start);
        if (target && (intent.v !== 0 || intent.w !== 0)) {
            feedback = AssistControl.track(state, target, intent, settings);
            command = {v: feedback.v, w: feedback.w};
            message = "Following safe trajectory";
        } else {
            command = {v: 0, w: 0};
            message = intent.v || intent.w ? "Braking: waiting for a usable plan" : "Command released; braking";
        }
        requestPlan();
    } else message = "Manual control: assistance off";

    let next = Simulation.plant(state, command, settings.response);
    const padding = Math.max(Math.abs(state.v), Math.abs(next.v)) * 0.1;
    const allowed = reactive && reactive.recovering ?
        Reactive.recoveryStep(state, next, obstacles, settings) && Reactive.recoveryBrake(next, obstacles, settings) :
        Navigation.admissible(next, obstacles, settings, padding) && Navigation.canBrake(next, obstacles, settings);
    if ($("assist").checked && !allowed) {
        command = {v: 0, w: 0};
        next = Navigation.advance(state, 0, 0);
        message = "Safety guard: braking (soft-cost or stopping-distance limit)";
    }
    // Hard-only guard remains active in manual mode. Never silently pass through a wall.
    const hardPadding = Math.max(Math.abs(state.v), Math.abs(next.v)) * 0.1;
    if (Navigation.clearance(next.x, next.y, obstacles) <= settings.radius + settings.margin + hardPadding) {
        next = {...state, v: 0, w: 0};
        message = "BLOCKED: step rejected at hard boundary; check footprint or reset pose";
    }
    state = next;
    time += 0.1;
    trail.push({...state});
    if (trail.length > 2000) trail.shift();
    render();
}

function render() {
    target = plan ? AssistControl.sample(plan.path, time - plan.request.start) : null;
    feedback = target ? AssistControl.track(state, target, intent, settings) : null;
    const key = JSON.stringify([settings, $("scene").value, Math.round(Math.abs(state.v) * 20)]);
    if (key !== backgroundKey) {
        backgroundView.drawCostmap(obstacles, {...settings, initialSpeed: state.v});
        backgroundKey = key;
    }
    context.drawImage(background, 0, 0);
    view.drawPath(trail, "#dc9cff", false, false);
    const referenceStart = reactive && reactive.path.length ? reactive.path[0] : state;
    const reference = $("method").value === "beam" ?
        Navigation.reference(referenceStart, {...settings, speed: intent.v, turn: intent.w}) :
        Reactive.requestedPath(referenceStart, intent, settings.horizon);
    view.drawPath(reference, "#69bbff", true, false);
    if (plan) {
        const index = Math.max(0, Math.floor((time - plan.request.start) / 0.1));
        view.drawPath(plan.path.slice(index), "#68e6ba", false, false);
    }
    if (reactive) {
        if (reactive.cloud && $("showSamples").checked) {
            context.save();
            context.globalAlpha = 0.18;
            for (const sample of reactive.cloud) view.drawPath(sample.path, sample.safe ? "#a9c0d2" : "#ff7777", false, false);
            context.restore();
        }
        view.drawPath(reactive.path, "#68e6ba", false, false);
        if (reactive.diagnostics || reactive.comparison) {
            const comparison = reactive.diagnostics || reactive.comparison;
            const requested = comparison.requestedPose;
            const projected = comparison.projectedPose;
            context.strokeStyle = "white";
            context.beginPath();
            context.moveTo(requested.x * 90, (8 - requested.y) * 90);
            context.lineTo(projected.x * 90, (8 - projected.y) * 90);
            context.stroke();
            for (const [pose, color] of [[requested, "#69bbff"], [projected, "#68e6ba"]]) {
                context.strokeStyle = color;
                context.beginPath(); context.arc(pose.x * 90, (8 - pose.y) * 90, 8, 0, Math.PI * 2); context.stroke();
                context.beginPath(); context.moveTo(pose.x * 90, (8 - pose.y) * 90);
                context.lineTo(pose.x * 90 + 18 * Math.cos(pose.heading), (8 - pose.y) * 90 - 18 * Math.sin(pose.heading));
                context.stroke();
            }
        }
        const px = state.x * 90;
        const py = (8 - state.y) * 90;
        for (let bin = 0; bin < reactive.blocked.length; bin++) {
            const bearing = bin * Math.PI * 2 / reactive.blocked.length;
            context.strokeStyle = reactive.blocked[bin] ? "#ef7777" : "#68e6ba";
            context.beginPath();
            context.moveTo(px + 37 * Math.cos(bearing), py - 37 * Math.sin(bearing));
            context.lineTo(px + 44 * Math.cos(bearing), py - 44 * Math.sin(bearing));
            context.stroke();
        }
        if (reactive.selected !== null) {
            context.strokeStyle = "#ffdb69";
            context.beginPath(); context.moveTo(px, py);
            context.lineTo(px + 85 * Math.cos(reactive.selected), py - 85 * Math.sin(reactive.selected));
            context.stroke();
        }
    }
    view.drawRobot(state, settings);
    if (target) {
        context.strokeStyle = "white";
        context.beginPath();
        context.arc(target.x * 90, (8 - target.y) * 90, 7, 0, Math.PI * 2);
        context.stroke();
    }
    const errors = feedback ? `along ${feedback.along.toFixed(3)} m | lateral ${feedback.across.toFixed(3)} m | heading ${(feedback.heading * 180 / Math.PI).toFixed(1)} deg` : "no active tracking target";
    $("status").textContent = `${message}${busy ? " · planning…" : ""}\n` +
        `Human v / w: ${intent.v.toFixed(2)} / ${intent.w.toFixed(2)} | Assisted: ${command.v.toFixed(2)} / ${command.w.toFixed(2)} | Actual: ${state.v.toFixed(2)} / ${state.w.toFixed(2)}\n` +
        `${errors}\nPlan age: ${plan ? (time - plan.request.start).toFixed(2) + " s" : "—"} | Compute: ${elapsed.toFixed(2)} ms | Cost limit: ${Navigation.tolerance(state.v, settings).toFixed(2)}`;
    $("methodInfo").textContent = $("method").value === "beam" ?
        "Trajectory search + time-indexed tracker. Planning delay controls apply." :
        "Direct reactive velocity control every 100 ms. No worker search, plan delay, or trajectory tracker.";
    $("engine").hidden = $("method").value !== "beam";
    $("mppiSettings").hidden = $("method").value !== "mppi";
    $("dwaSettings").hidden = $("method").value === "mppi";
    if ($("method").value === "mppi") $("methodInfo").textContent =
        "MPPI optimizes changing velocity sequences, shifts the previous solution, and executes the first step. CPU sampling can delay playback.";
    const comparison = reactive && reactive.diagnostics;
    $("dwaMetrics").textContent = comparison ?
        `DWA nominal pose error at +${settings.dwaLookahead.toFixed(2)} s: ${comparison.positionError.toFixed(3)} m, ` +
        `${(comparison.headingError * 180 / Math.PI).toFixed(1)} deg | Score ${comparison.score.toFixed(3)}\n` +
        `Weighted terms: position ${comparison.terms.position.toFixed(3)}, heading ${comparison.terms.heading.toFixed(3)}, ` +
        `speed ${comparison.terms.speed.toFixed(3)}, cost ${comparison.terms.cost.toFixed(3)}, ` +
        `turn ${comparison.terms.turn.toFixed(3)}, smoothing ${comparison.terms.smooth.toFixed(3)}` : "";
    const sampled = reactive && reactive.stats;
    const mppiPose = reactive && reactive.comparison;
    $("mppiMetrics").textContent = sampled ?
        `MPPI: ${sampled.valid}/${sampled.evaluated} feasible samples | iterations ${sampled.iterations} | effective samples ${sampled.effectiveSamples.toFixed(1)}` +
        `${sampled.budgetHit ? " | sampling budget reached" : ""}${sampled.fallback ? " | unsafe mean: best safe sample used" : ""}\n` +
        (mppiPose ? `Pose error at +${settings.mppiLookahead.toFixed(1)} s: ${mppiPose.positionError.toFixed(3)} m, ` +
            `${(mppiPose.headingError * 180 / Math.PI).toFixed(1)} deg | cost ${mppiPose.score.toFixed(3)}` : "No feasible output") : "";
    drawStick();
}

function drawStick() {
    const ctx = $("stick").getContext("2d");
    ctx.clearRect(0, 0, 240, 240);
    ctx.strokeStyle = "#455b6b";
    ctx.beginPath(); ctx.arc(120, 120, 88, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(120, 25); ctx.lineTo(120, 215); ctx.moveTo(25, 120); ctx.lineTo(215, 120); ctx.stroke();
    ctx.fillStyle = pointer === null ? "#90a9ba" : "#68e6ba";
    ctx.beginPath(); ctx.arc(120 + stick.x * 88, 120 + stick.y * 88, 24, 0, Math.PI * 2); ctx.fill();
}

function release() {
    stick = {x: 0, y: 0};
    intent = {v: 0, w: 0};
    pointer = null;
    invalidate();
    render();
}
function moveStick(event) {
    if (event.pointerId !== pointer) return;
    const rect = $("stick").getBoundingClientRect();
    let x = ((event.clientX - rect.left) / rect.width * 240 - 120) / 88;
    let y = ((event.clientY - rect.top) / rect.height * 240 - 120) / 88;
    const length = Math.hypot(x, y);
    if (length < 0.06) { x = 0; y = 0; }
    if (length > 1) { x /= length; y /= length; }
    stick = {x, y};
    drawStick();
}
$("stick").onpointerdown = event => {
    if (pointer !== null) return;
    pointer = event.pointerId;
    $("stick").setPointerCapture(pointer);
    moveStick(event);
};
$("stick").onpointermove = moveStick;
for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
    $("stick").addEventListener(name, event => { if (event.pointerId === pointer) release(); });
}
window.addEventListener("blur", release);
document.addEventListener("visibilitychange", () => { if (document.hidden) release(); });
window.addEventListener("keydown", event => { if (event.key === "Escape") release(); });
$("stop").onclick = release;
$("assist").onchange = () => { invalidate(); render(); };
$("method").onchange = release;
$("showSamples").onchange = render;
$("reset").onclick = () => {
    state = {x: 2, y: 4, heading: 0, v: 0, w: 0};
    trail = [state];
    release();
};
$("scene").onchange = () => { obstacles = scenes[$("scene").value]; $("reset").onclick(); };
for (const input of document.querySelectorAll("input[type=number]")) input.onchange = () => {
    release();
    const valid = readSettings();
    $("settingsError").textContent = valid ? "" : message + ". Keeping the previous valid settings.";
    render();
};
canvas.onclick = event => {
    const rect = canvas.getBoundingClientRect();
    const x = (event.clientX - rect.left) / rect.width * 12;
    const y = 8 - (event.clientY - rect.top) / rect.height * 8;
    if (!event.shiftKey && Navigation.clearance(x, y, obstacles) <= settings.radius + settings.margin) {
        message = "Choose a pose outside hard inflation";
        render();
        return;
    }
    const heading = event.shiftKey ? Math.atan2(y - state.y, x - state.x) : state.heading;
    state = {x: event.shiftKey ? state.x : x, y: event.shiftKey ? state.y : y, heading, v: 0, w: 0};
    trail = [state];
    release();
};
$("export").onclick = () => {
    $("config").hidden = false;
    $("config").value = JSON.stringify({model: "joystick-assist-demo", method: $("method").value, ...settings}, null, 2);
    $("config").select();
};
readSettings();
render();
setInterval(tick, 100);
