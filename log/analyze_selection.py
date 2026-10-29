"""Summarize MPPI selection diagnostics from a navigation JSONL capture."""
import argparse
import collections
import csv
import json
from pathlib import Path


def read_selection(path):
    rows = []
    decisions = {}
    with path.open(encoding="utf-8") as source:
        for line in source:
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if record.get("type") == "decision":
                decisions[record.get("plan_id")] = record
            if record.get("type") != "plan" or not record.get("selection"):
                continue
            selection = record["selection"]
            row = {"plan_id": record["id"], "time": record["host_time"],
                   "intent_v": record["intent"][0], "intent_w": record["intent"][1],
                   "selected_v": record["command"][0], "selected_w": record["command"][1],
                   "source": selection["source"], "reason": record["reason"],
                   "effective_samples": selection["effective_samples"]}
            for name in ("human", "best", "mean"):
                candidate = selection[name]
                row[name + "_valid"] = candidate.get("valid", False)
                row[name + "_reason"] = candidate.get("reason", "not_evaluated")
                row[name + "_score"] = candidate.get("score")
                row[name + "_v"] = candidate.get("first_command", [None, None])[0]
                row[name + "_mean_v"] = candidate.get("mean_linear")
                for key in ("check_time", "raw_cost", "padded_cost", "allowed_cost", "padding"):
                    row[name + "_" + key] = candidate.get(key)
                for key, value in candidate.get("costs", {}).items():
                    row[name + "_cost_" + key] = value
            rows.append(row)
    for row in rows:
        decision = decisions.get(row["plan_id"], {})
        row["sent_v"] = decision.get("command", [None, None])[0]
        row["execution_reason"] = decision.get("reason", "no decision logged")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", nargs="?", type=Path)
    parser.add_argument("--csv", type=Path, help="Export candidate scores, cost terms, and execution decisions")
    args = parser.parse_args()
    files = [p for p in Path(__file__).parent.glob("navigation_*.jsonl") if p.stat().st_size]
    path = args.file or (max(files, key=lambda p: p.stat().st_mtime) if files else None)
    if path is None:
        parser.error("No navigation capture found")
    rows = read_selection(path)
    if not rows:
        parser.error("No selection diagnostics in this capture. Run the rebuilt app with MPPI assistance enabled.")
    active = [row for row in rows if abs(row["intent_v"]) > 0.03]
    compared = [row for row in active if row["mean_valid"] and row["best_valid"]]
    worse = [row for row in compared if row["mean_score"] > row["best_score"] + 1e-9]
    print(f"{path.name}: {len(rows)} plans; {len(active)} with linear intent above 0.03 m/s")
    print("Human candidate:", dict(collections.Counter(row["human_reason"] for row in active)))
    print("Selection sources:", dict(collections.Counter(row["source"] for row in active)))
    print(f"Mean costs more than best: {len(worse)}/{len(compared)} comparable active plans")
    print("Execution decisions:", dict(collections.Counter(row["execution_reason"] for row in active)))
    print("Largest mean-minus-best score gaps (costs are lower-is-better):")
    for row in sorted(worse, key=lambda r: r["mean_score"] - r["best_score"], reverse=True)[:10]:
        print(f"  Plan {row['plan_id']}: intent v={row['intent_v']:.3f}, "
              f"human={row['human_reason']}, best v={row['best_v']:.3f}, "
              f"mean v={row['mean_v']:.3f}, score gap={row['mean_score'] - row['best_score']:.5f}")
    if args.csv:
        fields = sorted({key for row in rows for key in row})
        with args.csv.open("w", newline="", encoding="utf-8") as target:
            writer = csv.DictWriter(target, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        print(f"Saved {args.csv}")


if __name__ == "__main__":
    main()
