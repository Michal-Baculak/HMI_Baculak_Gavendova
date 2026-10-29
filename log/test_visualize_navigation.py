import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from visualize_navigation import advance, replay
from analyze_selection import read_selection


class ViewerTests(unittest.TestCase):
    def test_selection_diagnostics(self):
        candidate = {"evaluated": True, "valid": True, "reason": "valid", "score": 0.1,
                     "first_command": [0.02, 0], "mean_linear": 0.1, "costs": {"speed": 0.1}}
        plan = {"type": "plan", "id": 7, "host_time": 10, "intent": [0.2, 0], "command": [0.02, 0],
                "reason": "MPPI velocity-sequence assistance", "selection": {
                    "source": "weighted_mean", "effective_samples": 10,
                    "human": {"evaluated": True, "valid": False, "score": None,
                              "reason": "braking_continuation", "check_time": 0.4},
                    "best": candidate, "mean": {**candidate, "score": 0.2}}}
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "selection.jsonl"
            path.write_text(json.dumps(plan) + '\n' + json.dumps({"type": "decision", "plan_id": 7,
                "command": [0, 0], "reason": "Final guard rejected"}) + '\n', encoding="utf-8")
            rows = read_selection(path)
        self.assertEqual(rows[0]["human_score"], None)
        self.assertEqual(rows[0]["human_reason"], "braking_continuation")
        self.assertEqual(rows[0]["best_score"], 0.1)
        self.assertEqual(rows[0]["mean_score"], 0.2)
        self.assertEqual(rows[0]["sent_v"], 0)
        self.assertEqual(rows[0]["execution_reason"], "Final guard rejected")

    def test_arc_and_command_hold(self):
        arc = advance([0, 0, 0], 1, 1, math.pi / 2)
        self.assertAlmostEqual(arc[0], 1)
        self.assertAlmostEqual(arc[1], 1)
        commands = [{"host_time": 9, "v": 1, "w": 0}, {"host_time": 11, "v": 0, "w": 0}]
        path = replay(commands, 10, 12, [0, 0, 0])
        self.assertAlmostEqual(path[-1][1], 1)
        self.assertAlmostEqual(path[-1][0], 12)

    def test_render_recording(self):
        records = [{"type": "plan", "id": 1, "controller": "mppi", "state": [100, 0, 0, 0, 0, 0],
                    "state_received_time": 1000, "generation": 0, "dt": 0.03, "compute_ms": 10,
                    "intent": [0.5, 0], "controls": [[0.5, 0]] * 20,
                    "path": [[100 + i * 0.1, i * 0.04, 0, 0, 0.4, 0] for i in range(21)],
                    "reference": [[100 + i * 0.1, i * 0.05, 0, 0, 0.5, 0] for i in range(21)], "reason": "Sample recording"}]
        for i in range(21):
            records.append({"type": "odometry", "generation": 0, "received_time": 1000 + i * 0.1,
                            "state": [100 + i * 0.1, i * 0.035, i * 0.002, 0, 0.35, 0]})
            records.append({"type": "command", "host_time": 1000 + i * 0.1, "v": 0.4, "w": 0})
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / "test.jsonl"
            image = Path(directory) / "test.png"
            path.write_text("\n".join(json.dumps(record) for record in records) + "\n{", encoding="utf-8")
            result = subprocess.run([sys.executable, str(Path(__file__).with_name("visualize_navigation.py")),
                                     str(path), "--save", str(image)], env={**os.environ, "MPLBACKEND": "Agg"},
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertGreater(image.stat().st_size, 10000)
            self.assertIn("Skipping incomplete", result.stdout)
            # Keep an inspection copy under the existing build directory.
            preview = Path(__file__).parent.parent / "build" / "dwa-syntax" / "navigation_log_preview.png"
            if preview.parent.exists():
                preview.write_bytes(image.read_bytes())


if __name__ == "__main__":
    unittest.main()
