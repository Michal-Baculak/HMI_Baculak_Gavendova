"""Browse navigation JSONL logs. Requires matplotlib (and its numpy dependency)."""
import argparse
import bisect
import json
import math
from pathlib import Path


def load(path):
    records = []
    with path.open(encoding="utf-8") as source:
        for number, line in enumerate(source, 1):
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError:
                print(f"Skipping incomplete/invalid line {number}")
    return records


def advance(pose, v, w, dt):
    x, y, heading = pose
    turn = w * dt
    if abs(w) < 1e-9:
        x += v * dt * math.cos(heading)
        y += v * dt * math.sin(heading)
    else:
        x += v / w * (math.sin(heading + turn) - math.sin(heading))
        y += v / w * (math.cos(heading) - math.cos(heading + turn))
    return [x, y, heading + turn]


def replay(commands, start, end, pose):
    """Ideal kinematic replay of outgoing setpoints with zero-order hold."""
    times = [command["host_time"] for command in commands]
    index = bisect.bisect_right(times, start) - 1
    v = commands[index]["v"] if index >= 0 else 0
    w = commands[index]["w"] if index >= 0 else 0
    result = [[start, *pose]]
    now = start
    for command in commands[index + 1:]:
        if command["host_time"] > end:
            break
        target = command["host_time"]
        while now < target - 1e-9:
            dt = min(0.02, target - now)
            pose = advance(pose, v, w, dt)
            now += dt
            result.append([now, *pose])
        v, w = command["v"], command["w"]
    while now < end - 1e-9:
        dt = min(0.02, end - now)
        pose = advance(pose, v, w, dt)
        now += dt
        result.append([now, *pose])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", nargs="?", type=Path, help="Default: newest log beside this script")
    parser.add_argument("--plan", type=int, help="Initial plan ID")
    parser.add_argument("--save", type=Path, help="Save a PNG instead of opening a window")
    args = parser.parse_args()
    files = sorted(Path(__file__).parent.glob("navigation_*.jsonl"))
    path = args.file or (files[-1] if files else None)
    if path is None:
        parser.error("No navigation log found. Run the robot application first.")
    records = load(path)
    plans = [row for row in records if row["type"] == "plan"]
    commands = sorted((row for row in records if row["type"] == "command"), key=lambda row: row["host_time"])
    odometry = [row for row in records if row["type"] == "odometry"]
    decisions = {row["plan_id"]: row for row in records if row["type"] == "decision" and row["assisted"]}
    if not plans:
        parser.error("No live plans in this log. Enable assisted control and select MPPI or DWA.")
    import numpy as np
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Slider

    initial = next((i for i, row in enumerate(plans) if row["id"] == args.plan), 0)
    if args.plan is not None and plans[initial]["id"] != args.plan:
        parser.error(f"Plan {args.plan} is absent")
    fig = plt.figure(figsize=(14, 8))
    grid = fig.add_gridspec(3, 2, width_ratios=[1.2, 1])
    xy = fig.add_subplot(grid[:, 0])
    axes = [fig.add_subplot(grid[i, 1]) for i in range(3)]
    fig.subplots_adjust(bottom=0.16, top=0.83, hspace=0.38)
    slider = None

    def draw(index):
        plan = plans[int(index)]
        for axis in [xy, *axes]:
            axis.clear()
            axis.grid(alpha=0.25)
        state = plan["state"]
        start = plan["state_received_time"]
        predicted = np.asarray(plan["path"], dtype=float)
        reference = np.asarray(plan["reference"], dtype=float)
        duration = predicted[-1, 0] - state[0] if len(predicted) else 2.0
        end = start + duration
        measured = [row for row in odometry if row["generation"] == plan["generation"] and
                    state[0] <= row["state"][0] <= state[0] + duration]
        actual = np.asarray([row["state"] for row in measured], dtype=float)
        # Pose alignment uses acquisition-clock deltas; command alignment uses
        # monotonic host receive/send times. Never subtract the two clocks.
        if len(reference):
            xy.plot(reference[:, 1], reference[:, 2], "--", color="tab:blue", label="Human reference")
        if len(predicted):
            xy.plot(predicted[:, 1], predicted[:, 2], color="tab:green", label="Selected prediction")
        if len(actual):
            xy.plot(actual[:, 1], actual[:, 2], color="black", label="Actual odometry")
        coverage_end = min(end, max((row["received_time"] for row in measured), default=start))
        sent_replay = np.asarray(replay(commands, start, coverage_end, state[1:4]))
        xy.plot(sent_replay[:, 1], sent_replay[:, 2], ":", color="tab:orange", label="Outgoing setpoints: ideal replay")
        xy.plot(state[1], state[2], "ko")
        xy.quiver(state[1], state[2], math.cos(state[3]), math.sin(state[3]), scale=8)
        xmin, xmax = xy.get_xlim()
        ymin, ymax = xy.get_ylim()
        half_span = max(xmax - xmin, ymax - ymin, 1.0) * 0.6
        xy.set_xlim((xmin + xmax) / 2 - half_span, (xmin + xmax) / 2 + half_span)
        xy.set_ylim((ymin + ymax) / 2 - half_span, (ymin + ymax) / 2 + half_span)
        xy.set(xlabel="Odom x [m]", ylabel="Odom y [m]", title="Future motion from this planning instant", aspect="equal")
        xy.legend(fontsize=8)
        controls = np.asarray(plan["controls"], dtype=float)
        subset = [row for row in commands if start <= row["host_time"] <= end]
        prior = [row for row in commands if row["host_time"] < start]
        if prior:
            subset.insert(0, {**prior[-1], "host_time": start})
        for component, axis in enumerate(axes[:2]):
            axis.axhline(plan["intent"][component], color="tab:blue", linestyle="--", label="Human request")
            if len(controls) and len(predicted) == len(controls) + 1:
                axis.step(predicted[:-1, 0] - state[0], controls[:, component], where="post", color="tab:purple", label="Selected sequence targets")
            if len(predicted):
                axis.plot(predicted[:, 0] - state[0], predicted[:, 4 + component], color="tab:green", label="Predicted velocity")
            if subset:
                axis.step([row["host_time"] - start for row in subset], [row["v" if component == 0 else "w"] for row in subset],
                          where="post", color="tab:orange", label="Outgoing setpoints")
            if len(actual):
                axis.plot(actual[:, 0] - state[0], actual[:, 4 + component], color="black", label="Odometry")
            axis.set(xlim=(0, max(duration, 0.1)), ylabel="v [m/s]" if component == 0 else "yaw rate [rad/s]")
        axes[0].legend(fontsize=7, ncol=2)
        error = axes[2]
        if len(predicted) > 1 and len(actual):
            px = np.interp(actual[:, 0], predicted[:, 0], predicted[:, 1])
            py = np.interp(actual[:, 0], predicted[:, 0], predicted[:, 2])
            error.plot(actual[:, 0] - state[0], np.hypot(actual[:, 1] - px, actual[:, 2] - py), color="tab:red")
        error.set(xlabel="Seconds after initial odometry sample", ylabel="Position error [m]", xlim=(0, max(duration, 0.1)))
        decision = decisions.get(plan["id"], {})
        selection_text = ""
        if plan.get("selection"):
            selection = plan["selection"]
            labels = []
            for name in ("human", "best", "mean"):
                candidate = selection[name]
                if not candidate.get("evaluated"):
                    labels.append(f"{name}: not evaluated")
                elif candidate["valid"]:
                    labels.append(f"{name}: score {candidate['score']:.4f}, v {candidate['first_command'][0]:.3f}")
                else:
                    labels.append(f"{name}: {candidate['reason']} at {candidate['check_time']:.2f}s")
            selection_text = "\n" + " | ".join(labels) + f"\nSelection: {selection['source']}"
            fig.subplots_adjust(top=0.76)
        fig.suptitle(f"{path.name}\nPlan {plan['id']} | {plan['controller'].upper()} | compute {plan['compute_ms']:.1f} ms | "
                     f"callback {plan['dt'] * 1000:.0f} ms\n{decision.get('reason', plan['reason'])}\n"
                     "Later replans change the executed commands: one full predicted horizon is not committed."
                     + selection_text, fontsize=10)
        fig.canvas.draw_idle()

    if not args.save and len(plans) > 1:
        slider = Slider(fig.add_axes([0.16, 0.05, 0.70, 0.03]), "Plan index", 0, len(plans) - 1, valinit=initial, valstep=1)
        slider.on_changed(draw)

        def key(event):
            if event.key in ("left", "right"):
                step = -1 if event.key == "left" else 1
                slider.set_val(max(0, min(len(plans) - 1, slider.val + step)))
        fig.canvas.mpl_connect("key_press_event", key)
    draw(initial)
    print(f"Loaded {len(plans)} plans, {len(commands)} commands, {len(odometry)} odometry samples from {path}")
    if args.save:
        fig.savefig(args.save, dpi=150)
        print(f"Saved {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
