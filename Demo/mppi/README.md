# MPPI joystick demo

Open `index.html`, or go directly to
[the shared joystick UI](../joystick-assist/index.html?method=mppi). This demo has its
own algorithm folder and reuses the existing map, joystick, renderer and plant.
Switch Method between MPPI and DWA for comparison. No server or packages are needed.
The browser does not change robot settings. A corresponding optional C++ controller
is documented in [the controller interface guide](../../demoRMR/navigation/CONTROLLERS.md).

Blue is the ideal human-requested arc, with immediate requested velocities. Green
is the chosen, acceleration-limited prediction. Purple is actual simulated motion.
Faint gray/red paths show up to 24 feasible/rejected sampled rollouts. Blue and
green pose markers compare the requested and selected poses at the chosen lookahead.

## Algorithm

This is a small **MPPI-style sampling controller**, inspired by the exponential
rollout weighting and receding-horizon control in
[Williams, Aldrich and Theodorou](https://arxiv.org/abs/1509.01149).
It is a practical visualization, not an exact reproduction of their importance-
sampling derivation or a GPU implementation.

1. Shift the previous control sequence forward one 0.1 s step. Reset it after
   release, sign reversal, a large intent change, reset, or parameter changes.
2. Add Gaussian linear/angular perturbations, held for 0.4 s blocks to explore
   sustained turns. Clamp controls to the requested translation direction and yaw
   limit. Also evaluate the nominal, human-requested and braking sequences.
3. Predict each sequence using the existing acceleration-limited model. Reject
   hard/soft cost violations and invalid braking continuations at every step.
   Existing slow soft-cost recovery is supported; hard geometry is never relaxed.
4. Score integrated position, heading, speed, costmap and smoothness errors, plus
   the position/heading error at the configured future lookahead. The requested
   reference does not assume acceleration limits.
5. Form `weight[k] = exp(-(score[k] - minimumScore) / temperature)`, normalize,
   and take the weighted average of the sampled control sequences. This is the
   nominal sequence plus the weighted effective perturbation.
6. Re-simulate and safety-check that average. Feasible samples can average into an
   infeasible route between obstacles. In that case use the best checked sample.
   With no safe sequence, brake. Execute only the first sequence target and
   recompute from measured simulated state next tick. Acceleration limiting is
   part of motion prediction and plant response, not a conversion of predicted
   velocity into another outgoing target.

The implementation uses time-correlated perturbations, bounded controls, manually
scored costs and feasibility rejection. It omits the paper's full Gaussian proposal-
likelihood/control-cost correction. It should therefore be read as a simplified
MPPI-style demo rather than a theoretically exact MPPI implementation.

## Tuning

- **Horizon:** how far sequences predict. MPPI can change controls within this
  horizon; DWA holds one sampled velocity pair throughout its rollout.
- **Pose lookahead:** where to compare candidate and requested future poses;
  it must not exceed the MPPI horizon.
- **Samples/iterations:** more computation for wider exploration/refinement.
- **Temperature:** low values concentrate on the best few rollouts; higher values
  average more candidates and can blend incompatible avoidance sides.
- **Noise:** larger angular noise explores stronger turns; linear noise explores
  slowing. A repeatable seed controls sampling.
- **Weights:** position/heading follow intent, speed favors continued travel,
  costmap favors clearance, smoothing discourages abrupt velocity changes.
- **Compute budget:** stops generating samples after the elapsed budget. The
  initial three seed evaluations and final validation remain mandatory, so this
  is a soft budget, not a maximum execution-time guarantee.

The readout reports actual computation time, feasible/evaluated counts, attempted
sampling rounds, whether the budget was reached, and effective sample count
`1 / sum(normalizedWeight^2)`. A value near 1 means one rollout dominates.
Unsafe-mean fallback is reported explicitly. Export tuning includes MPPI parameters.

Defaults: 3 s horizon, 2 s lookahead, 256 rollouts per iteration, 2 iterations,
temperature 0.15, linear/angular noise 0.25 m/s and 0.9 rad/s, 1.5 rad/s yaw limit,
40 ms sampling budget, seed 7. Scoring weights are 4 / 0.35 / 8 / 0 / 0.2.
Sampling runs on the browser CPU/main thread, so it can delay input and playback;
it is not inherently faster than DWA. Prediction uses nominal dynamics and the
plant response defaults to 0.85. No moving obstacles or sensing uncertainty.
With the default budget, one local 100-update Node wall approach measured about
51 ms median / 60 ms p95, including mandatory validation after sampling. It steered
away without a collision or execution-guard intervention. These are observed demo
timings, not hardware or browser latency guarantees. A fixed seed repeats a run
only when the sampling count is also fixed; wall-clock budgets vary that count.

## Validation

```text
node Demo/mppi/mppi.test.js
node Demo/joystick-assist/ui.test.js
```

Tests cover fixed-seed replay, released input, reversal, rotation, hard rejection,
soft recovery, and a 10 s closed-loop wall approach with all chosen predictions
and stopping continuations checked. Timing checks disable the sampling budget to
make deterministic algorithm comparisons; their durations are not default-budget
browser performance claims. Visually compare a held-forward wall approach, then
mixed turning commands, release, and the same scene under DWA.
