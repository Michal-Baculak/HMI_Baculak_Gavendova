"use strict";
importScripts("../shared/planner.js");
self.onmessage = event => {
    const {id, state, obstacles, settings} = event.data;
    try {
        const start = performance.now();
        const result = Navigation.plan(state, obstacles, settings);
        self.postMessage({id, result, elapsed: performance.now() - start});
    } catch (error) {
        self.postMessage({id, error: error.message});
    }
};
