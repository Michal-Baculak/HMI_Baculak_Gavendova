/* CPU-only MPPI-style demo: sampled control sequences and exponential weighting. */
(function (root) {
    "use strict";
    const nav = typeof module !== "undefined" ? require("../shared/planner.js") : root.Navigation;
    const reactive = typeof module !== "undefined" ? require("../joystick-assist/reactive.js") : root.Reactive;
    const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
    const angle = v => Math.atan2(Math.sin(v), Math.cos(v));

    function choose(state, intent, obstacles, settings, memory = {}) {
        const started = performance.now();
        const stats = {evaluated: 0, valid: 0, iterations: 0, effectiveSamples: 0, budgetHit: false, fallback: false};
        const stopped = {command: {v: 0, w: 0}, path: [], memory: {}, blocked: [], selected: null,
            cloud: [], stats, recovering: false, status: "MPPI: no safe sequence; braking"};
        if (intent.v === 0 && intent.w === 0) return {...stopped, status: "Command released; braking"};
        if (nav.cost(state.x, state.y, obstacles, settings) >= 1) {
            return {...stopped, status: "MPPI: footprint is in hard inflation or outside map"};
        }
        const recovering = !nav.admissible(state, obstacles, settings) || !nav.canBrake(state, obstacles, settings);
        stopped.recovering = recovering;
        if (recovering && !reactive.recoveryBrake(state, obstacles, settings)) return stopped;
        const count = Math.round(settings.mppiHorizon / 0.1);
        const wantedV = recovering ? clamp(intent.v, -0.15, 0.15) : intent.v;
        const wantedW = clamp(intent.w, -settings.mppiMaxTurn, settings.mppiMaxTurn);
        const desired = reactive.requestedPath(state, intent, settings.mppiHorizon);
        const requestedPose = reactive.poseAt(desired, settings.mppiLookahead);
        const compatible = memory.sequence && memory.sequence.length === count && memory.intent &&
            memory.intent.v * intent.v >= 0 && Math.abs(memory.intent.v - intent.v) < 0.2 &&
            Math.abs(memory.intent.w - intent.w) < 0.5;
        const human = Array.from({length: count}, () => ({v: wantedV, w: wantedW}));
        let nominal = compatible ? memory.sequence.slice(1).concat([{v: wantedV, w: wantedW}]) : human;
        nominal = nominal.map(control => ({v: clamp(control.v, Math.min(0, wantedV), Math.max(0, wantedV)),
            w: clamp(control.w, -settings.mppiMaxTurn, settings.mppiMaxTurn)}));
        let seed = compatible ? memory.seed : settings.mppiSeed;
        function uniform() {
            seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
            return (seed + 1) / 4294967297;
        }
        function gaussian() {
            return Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
        }
        function evaluate(sequence) {
            sequence = sequence.map(control => ({...control}));
            const path = [state];
            let current = state;
            let score = 0;
            for (let i = 0; i < count; i++) {
                const control = sequence[i];
                if (Math.abs(current.v) <= 0.02 && Math.abs(control.v) <= 0.02) control.w = intent.w;
                const next = nav.advance(current, control.v, control.w);
                const padding = Math.max(Math.abs(current.v), Math.abs(next.v)) * 0.1;
                const safe = recovering ? reactive.recoveryStep(current, next, obstacles, settings) &&
                    reactive.recoveryBrake(next, obstacles, settings) :
                    nav.admissible(next, obstacles, settings, padding) && nav.canBrake(next, obstacles, settings);
                path.push(next);
                if (!safe) return {sequence, path, safe: false, score: Infinity};
                const reference = desired[i + 1];
                const positionError = (next.x - reference.x) ** 2 + (next.y - reference.y) ** 2;
                const headingError = angle(next.heading - reference.heading);
                score += 0.1 * (settings.mppiPositionWeight * positionError + settings.mppiHeadingWeight * headingError ** 2 +
                    settings.mppiSpeedWeight * (next.v - intent.v) ** 2 + settings.mppiCostWeight * nav.cost(next.x, next.y, obstacles, settings) +
                    settings.mppiSmoothWeight * ((next.w - current.w) ** 2 + (next.v - current.v) ** 2));
                current = next;
            }
            const projectedPose = reactive.poseAt(path, settings.mppiLookahead);
            const positionError = Math.hypot(projectedPose.x - requestedPose.x, projectedPose.y - requestedPose.y);
            const headingError = Math.abs(angle(projectedPose.heading - requestedPose.heading));
            score += settings.mppiPositionWeight * positionError ** 2 + settings.mppiHeadingWeight * headingError ** 2;
            return {sequence, path, safe: true, score, projectedPose, requestedPose, positionError, headingError};
        }
        let best = null;
        let selected = null;
        const cloud = [];
        for (let iteration = 0; iteration < settings.mppiIterations; iteration++) {
            const candidates = [];
            for (let sample = 0; sample < settings.mppiSamples; sample++) {
                if (sample >= 3 && performance.now() - started >= settings.mppiBudget) {
                    stats.budgetHit = true;
                    break;
                }
                let sequence;
                if (sample === 0) sequence = nominal;
                else if (sample === 1) sequence = human;
                else if (sample === 2) sequence = human.map(() => ({v: 0, w: 0}));
                else {
                    sequence = [];
                    let noiseV = 0;
                    let noiseW = 0;
                    for (let i = 0; i < count; i++) {
                        // Hold perturbations for 0.4 s to explore sustained turns.
                        if (i % 4 === 0) { noiseV = gaussian() * settings.mppiNoiseV; noiseW = gaussian() * settings.mppiNoiseW; }
                        sequence.push({v: clamp(nominal[i].v + noiseV, Math.min(0, wantedV), Math.max(0, wantedV)),
                            w: clamp(nominal[i].w + noiseW, -settings.mppiMaxTurn, settings.mppiMaxTurn)});
                    }
                }
                const candidate = evaluate(sequence);
                stats.evaluated++;
                if (iteration === 0 && sample % Math.max(1, Math.floor(settings.mppiSamples / 24)) === 0 && cloud.length < 24) {
                    cloud.push({path: candidate.path, safe: candidate.safe});
                }
                if (!candidate.safe) continue;
                stats.valid++;
                candidates.push(candidate);
                if (!best || candidate.score < best.score) best = candidate;
            }
            stats.iterations++;
            if (!candidates.length) break;
            const minimum = Math.min(...candidates.map(c => c.score));
            let total = 0;
            let squared = 0;
            const weights = candidates.map(candidate => {
                const weight = Math.exp(-(candidate.score - minimum) / settings.mppiTemperature);
                total += weight;
                squared += weight * weight;
                return weight;
            });
            stats.effectiveSamples = total * total / squared;
            const average = Array.from({length: count}, () => ({v: 0, w: 0}));
            for (let k = 0; k < candidates.length; k++) {
                const weight = weights[k] / total;
                for (let i = 0; i < count; i++) {
                    average[i].v += weight * candidates[k].sequence[i].v;
                    average[i].w += weight * candidates[k].sequence[i].w;
                }
            }
            // Safe left/right paths can average into a wall. Always check the mean.
            const mean = evaluate(average);
            stats.fallback = !mean.safe;
            selected = mean.safe ? mean : best;
            nominal = selected.sequence;
            if (stats.budgetHit) break;
        }
        if (!selected) return {...stopped, cloud, stats};
        const first = selected.sequence[0];
        return {...stopped, command: {v: first.v, w: first.w}, path: selected.path, cloud, stats, recovering,
            memory: {sequence: selected.sequence, intent: {...intent}, seed},
            comparison: {projectedPose: selected.projectedPose, requestedPose: selected.requestedPose,
                positionError: selected.positionError, headingError: selected.headingError, score: selected.score},
            status: recovering ? "MPPI: slow soft-cost recovery" : "MPPI: sampled velocity-sequence assistance"};
    }

    if (typeof module !== "undefined") module.exports = {choose};
    else root.MPPI = {choose};
})(typeof globalThis !== "undefined" ? globalThis : this);
