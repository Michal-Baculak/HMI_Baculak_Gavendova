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

function update() {
    const status = document.getElementById("status");
    try {
        const settings = readSettings();
        const obstacles = scenes[document.getElementById("scene").value];
        const initial = {x: settings.x, y: settings.y, heading: settings.heading * Math.PI / 180,
            v: settings.initialSpeed, w: settings.initialTurn};
        const start = performance.now();
        const result = Navigation.plan(initial, obstacles, settings);
        const elapsed = performance.now() - start;
        view.drawCostmap(obstacles, settings);
        view.drawPath(result.desired, "#69bbff", true);
        view.drawPath(result.path, "#68e6ba", false);
        view.drawRobot(initial, settings);
        status.textContent = `${result.status} · ${elapsed.toFixed(0)} ms · initial max cost ${Navigation.tolerance(initial.v, settings).toFixed(2)}. Green labels show predicted m/s at one-second intervals.`;
    } catch (error) { status.textContent = error.message; }
}

let pending;
for (const input of document.querySelectorAll("input, select")) {
    input.addEventListener("input", () => { clearTimeout(pending); pending = setTimeout(update, 120); });
}
canvas.addEventListener("pointerdown", event => {
    const bounds = canvas.getBoundingClientRect();
    const x = (event.clientX - bounds.left) / bounds.width * 12;
    const y = 8 - (event.clientY - bounds.top) / bounds.height * 8;
    if (event.shiftKey) {
        document.getElementById("heading").value = (Math.atan2(y - Number(document.getElementById("y").value), x - Number(document.getElementById("x").value)) * 180 / Math.PI).toFixed(1);
    } else {
        document.getElementById("x").value = x.toFixed(2);
        document.getElementById("y").value = y.toFixed(2);
    }
    update();
});
document.getElementById("reset").onclick = () => {
    document.getElementById("x").value = 2;
    document.getElementById("y").value = 4;
    document.getElementById("heading").value = 0;
    update();
};
document.getElementById("replan").onclick = update;
update();
