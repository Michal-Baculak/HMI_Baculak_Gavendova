# DWA response benchmark

Measured 2026-10-22 on this workspace's Intel Core i7-6820HQ (2.70 GHz), Windows
x64, MSVC 19.39.33523. These are standalone measurements, not robot measurements.
No controller settings, safety checks or runtime behavior were changed.

## Method

The optional `dwa_benchmark` target uses the accepted configuration: 2 s horizon
and pose lookahead, 5 by 13 samples plus current/requested velocities, weights
4 / 0.35 / 8 / 0 / 0.05 / 0.2. Limits are forward/reverse 1 m/s, yaw 1.5 rad/s,
acceleration 0.6 m/s², braking 0.8 m/s², angular acceleration 2 rad/s². The control
interval is 30 ms. Costmaps are prebuilt 200 by 200 grids at 5 cm resolution.

Each snapshot is repeated 150 times after 10 warmups. Debug and Release run
sequentially, outside a debugger. Debug uses `/Od /Ob0 /RTC1 /MDd`; Release uses
`/O2 /Ob2 /DNDEBUG /MD`.

Two intervals are measured with `steady_clock`:

- **Compute:** controller construction, DWA reference generation, sampling, rollouts,
  scoring and all candidate braking checks.
- **Full:** compute plus outgoing acceleration limiting and the final safety check
  or braking fallback, using 30 ms assumed odometry age and 100 ms latency allowance.
  Compute time is included in the final guard's reaction interval, as in the app.

Map construction, worker queues, mutex contention, UI rendering, transport and motor
hardware are excluded. Counts also identify blocked/recovery snapshots and final
guard rejections. Identical Debug/Release output checksums confirm matching commands.

## Timings

Full calculation, milliseconds; p95 means 95% of the measured calls were no slower.

| Snapshot | Debug median | Debug p95 | Release median | Release p95 |
| --- | ---: | ---: | ---: | ---: |
| Open space, initially stationary | 2.38 | 4.22 | 0.50 | 1.04 |
| Open space, moving at 1 m/s | 10.55 | 15.61 | 2.29 | 5.30 |
| Open space, moving and turning | 8.76 | 15.57 | 2.99 | 5.33 |
| Wall approach, no admissible rollout | 4.57 | 8.55 | 1.09 | 2.41 |
| Moving parallel to wall | 10.12 | 16.26 | 3.42 | 6.66 |
| Slow soft-cost recovery | 8.49 | 15.30 | 1.63 | 4.43 |
| Hard-blocked footprint | 0.029 | 0.032 | 0.007 | 0.021 |

Largest full calculation observed: **19.81 ms Debug**, **7.30 ms Release**.
None of the 1,050 measured calls per build exceeded the 30 ms control interval.
This is an observed sample, not a worst-case execution-time guarantee. Actual map,
sample count, CPU load and scheduling can change timing substantially.

Raw measurements: [Debug](benchmarks/dwa-msvc-debug.txt),
[Release](benchmarks/dwa-msvc-release.txt).

## Motion response versus computation

A separate open-space simulation applies a step command at 30 ms intervals and
models motor acceleration/angular response at 0.85 of nominal, as in the demo.
Its time is simulated time, not elapsed benchmark runtime or measured hardware lag.

| Step request | First outgoing setpoint | Time to 50% actual speed | Time to 90% actual speed |
| --- | ---: | ---: | ---: |
| 0 to 1 m/s translation | 0.018 m/s | 0.99 s | 1.77 s |
| 0 to 1 rad/s pure rotation | 0.060 rad/s | 0.30 s | 0.54 s |

Thus visible buildup can last much longer than the computation. Nominal linear
acceleration is 0.6 m/s²; the first permitted increment is only `0.6 * 0.03 = 0.018`
m/s. Angular acceleration similarly limits the first increment to 0.06 rad/s.
Recovery deliberately caps translation at 0.15 m/s. The live controller uses actual
measured velocities, not the simulated 0.85 response factor.

The wall-approach snapshot (x=1 m, wall begins x=2.5 m, measured speed 0.65 m/s,
heading toward wall) returned no valid DWA candidate in all 150 repetitions.
The final command was a braking step, even though compute time was short.
The dynamic window only permits nearby velocities in the next 30 ms, and DWA
holds each sampled pair throughout its 2 s rollout. Small initial steering changes
can therefore still predict collision, causing braking before stronger steering
becomes available. This conservative behavior is distinct from computational lag.

Other code-level timing observations, not end-to-end measurements:

- Joystick mouse movement publishes immediately; the 50 ms timer is a held-input
  heartbeat, not a deliberate movement delay.
- Assisted output is computed on the next robot callback, approximately every
  30 ms on the observed setup. Snapshot processing/queue age can add delay.
- Status and path publication are throttled to approximately 100 ms; their refresh
  rate does not equal the control update rate.
- The 2 s horizon and 0.1 s latency allowance are prediction intervals, not waits.
- DWA runs under the control mutex, so Debug compute time also delays input and
  navigation-snapshot updates that need that mutex. This contention was not measured.

Use a Release build first. If response still feels slow, record live requested,
selected and measured velocities, callback/compute times, sensor ages and guard
rejections. Those distinguish motor acceleration, conservative rollout rejection
and actual queue delays before changing safety or acceleration assumptions.

## Reproduce

In an x64 Visual Studio developer command prompt, from the repository root:

```bat
cmake -S demoRMR/navigation -B build/dwa-benchmark-msvc-debug -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Debug -DNAVIGATION_BUILD_TESTS=OFF -DNAVIGATION_BUILD_BENCHMARKS=ON
cmake --build build/dwa-benchmark-msvc-debug --target dwa_benchmark
build\dwa-benchmark-msvc-debug\dwa_benchmark.exe 150

cmake -S demoRMR/navigation -B build/dwa-benchmark-msvc-release -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Release -DNAVIGATION_BUILD_TESTS=OFF -DNAVIGATION_BUILD_BENCHMARKS=ON
cmake --build build/dwa-benchmark-msvc-release --target dwa_benchmark
build\dwa-benchmark-msvc-release\dwa_benchmark.exe 150
```

The optional argument sets repetition count (30–10000). The benchmark never opens
a hardware connection and is not registered as a timing-sensitive pass/fail test.
