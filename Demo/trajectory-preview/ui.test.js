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
let drawn = 0;
const context = new Proxy({}, {get: () => () => { drawn++; }});
elements.map = {width: 1080, height: 720, getContext: () => context, addEventListener() {}};
elements.scene = {value: "wall", addEventListener() {}};
elements.status = {};
elements.reset = {};
elements.replan = {};
const sandbox = {
    Navigation: require("../shared/planner.js"), performance, setTimeout, clearTimeout,
    document: {getElementById: id => elements[id], querySelectorAll: () => []}
};
vm.createContext(sandbox);
vm.runInContext(fs.readFileSync(path.join(__dirname, "../shared/view.js"), "utf8"), sandbox);
vm.runInContext(fs.readFileSync(path.join(__dirname, "demo.js"), "utf8"), sandbox);
assert.match(elements.status.textContent, /Valid trajectory found/);
assert(drawn > 100, "Map drawing must run on startup.");
elements.x.value = "2.37";
elements.y.value = "4.23";
elements.heading.value = "13.7";
vm.runInContext("update()", sandbox);
assert.match(elements.status.textContent, /Valid trajectory found/);
console.log("UI startup and map-selected pose checks passed.");
