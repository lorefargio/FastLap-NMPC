#!/usr/bin/env python3
"""Compare run_sim.py results: compare_runs.py <label_a> <label_b> [...]

Per track: total cones, best flying lap and worst loop p99 over all repetitions.
The first label is the reference. Only official-report data is used.
"""
import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "test_results")


def load(label):
    with open(os.path.join(ROOT, label, "summary.json")) as f:
        runs = json.load(f)
    by_track = {}
    for r in runs:
        by_track.setdefault(r["track"], []).append(r)
    return by_track


def cell(runs):
    if not runs:
        return None, "-"
    bad = [r["status"] for r in runs if r["status"] != "OK"]
    valid = [r for r in runs if r["status"] == "OK"]
    laps = [min(r["laps"][1:] or r["laps"]) for r in valid]
    lap = sum(laps) / len(laps) if laps else None
    cones = "/".join(str(r["doo"]) for r in valid)
    txt = f"{lap:.2f} s, cones {cones}" if lap else "-"
    oc = sum(r["oc"] for r in valid)
    if oc:
        txt += f", OC {oc}"
    if bad:
        txt += f", INVALID: {', '.join(bad)}"
    return lap, txt


def main():
    labels = sys.argv[1:]
    if len(labels) < 2:
        sys.exit(__doc__)
    data = [load(x) for x in labels]
    tracks = [t for t in data[0] if any(t in d for d in data[1:])]
    print("Mean over repetitions of the best flying lap; cones listed per repetition.\n")
    print("| Track | " + " | ".join(labels) + " |\n|" + "---|" * (len(labels) + 1))
    for t in tracks:
        ref, first = cell(data[0].get(t))
        row = [first]
        for d in data[1:]:
            lap, txt = cell(d.get(t))
            row.append(txt + (f" ({lap - ref:+.2f})" if lap and ref else ""))
        print(f"| {t} | " + " | ".join(row) + " |")


if __name__ == "__main__":
    main()
