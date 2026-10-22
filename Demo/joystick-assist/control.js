/* Tunable, time-indexed feedback. No browser dependencies. */
(function (root) {
    "use strict";
    const clamp = (v, low, high) => Math.max(low, Math.min(high, v));
    const angle = v => Math.atan2(Math.sin(v), Math.cos(v));

    function sample(path, age) {
        if (!path.length || age < 0 || age >= (path.length - 1) * 0.1) return null;
        const index = Math.floor(age / 0.1);
        const a = path[index];
        const b = path[index + 1];
        const fraction = age / 0.1 - index;
        return {x: a.x + fraction * (b.x - a.x), y: a.y + fraction * (b.y - a.y),
            heading: a.heading + fraction * angle(b.heading - a.heading), v: b.v, w: b.w};
    }

    function track(state, target, intent, gains) {
        const dx = target.x - state.x;
        const dy = target.y - state.y;
        const along = Math.cos(state.heading) * dx + Math.sin(state.heading) * dy;
        const across = -Math.sin(state.heading) * dx + Math.cos(state.heading) * dy;
        const heading = angle(target.heading - state.heading);
        const direction = intent.v < 0 ? -1 : 1;
        return {v: clamp(target.v + gains.along * along, Math.min(0, intent.v), Math.max(0, intent.v)),
            w: clamp(target.w + gains.headingGain * heading + gains.lateral * direction * across, -1.5, 1.5),
            along, across, heading};
    }

    const api = {sample, track};
    if (typeof module !== "undefined") module.exports = api;
    else root.AssistControl = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
