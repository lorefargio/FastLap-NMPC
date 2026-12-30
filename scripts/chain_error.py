#!/usr/bin/env python3
"""
chain_error.py - how wrong is what the MPC is told, in runs with --chain slam|graph_slam.

  chain_error.py ../test_results/<label> [...]

What matters for the car is not the pose error on the map but the error relative to the cones:
a pose and a map shifted together do no harm. So, at every state sample, the cones the planner
gives to the MPC are placed in the car frame with the estimated pose, the true ones with the
true pose, and the lateral distance between the two is the error.

  beside   cones within 3 m of the center of mass, lengthwise: compare with safety_margin
  ahead    cones 8 to 15 m ahead: what the planned line is drawn on
Reads truth.csv, state.csv, tracks.jsonl written by run_sim.py.
"""
import bisect
import csv
import glob
import json
import math
import os
import sys

import yaml

TRACKS = os.path.join(os.environ.get("WS_DIR", "/workspace"), "pacsim", "tracks")


def table(path):
    with open(path) as f:
        return [[float(v) for v in r] for r in list(csv.reader(f))[1:]]


def wrap(a):
    return math.remainder(a, 2.0 * math.pi)


def interpolate(rows, times, t):
    i = bisect.bisect_left(times, t)
    if i == 0 or i == len(rows) or times[i] - times[i - 1] > 0.1:
        return None
    a, b = rows[i - 1], rows[i]
    u = (t - a[0]) / (b[0] - a[0])
    return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * wrap(b[3] - a[3])


def local(pose, p):
    c, s, dx, dy = math.cos(pose[2]), math.sin(pose[2]), p[0] - pose[0], p[1] - pose[1]
    return c * dx + s * dy, -s * dx + c * dy


def stats(v):
    if not v:
        return "      -       "
    v = sorted(abs(x) for x in v)
    return f"{v[len(v) // 2]:.2f} {v[int(0.95 * (len(v) - 1))]:.2f} {v[-1]:.2f}"


def evaluate(run):
    track = run.rstrip("/").split("/")[-2]
    with open(os.path.join(TRACKS, f"{track}_dense_centerline.yaml")) as f:
        t = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))["track"]
    sides = {k: [c["position"][:2] for c in t[k] or []] for k in ("left", "right")}
    truth = table(os.path.join(run, "truth.csv"))
    times = [r[0] for r in truth]
    states = table(os.path.join(run, "state.csv"))
    speeds = table(os.path.join(run, "velocity.csv"))
    speed_times = [r[0] for r in speeds]
    with open(os.path.join(run, "tracks.jsonl")) as f:
        maps = [json.loads(line) for line in f]
    e = {k: [] for k in ("x", "y", "psi", "beside", "ahead", "v", "beta", "r")}
    k = 0
    for row in states[::2]:
        now, x, y, psi, vx, vy, r = row
        true = interpolate(truth, times, now)
        while k + 1 < len(maps) and maps[k + 1]["t"] <= now:
            k += 1
        if true is None or not maps or maps[k]["t"] > now or math.hypot(vx, vy) < 1.0:
            continue
        est = (x, y, psi)
        e["x"].append(x - true[0])
        e["y"].append(y - true[1])
        e["psi"].append(math.degrees(wrap(psi - true[2])))
        v = interpolate(speeds, speed_times, now)
        if v is not None:
            e["v"].append(math.hypot(vx, vy) - math.hypot(v[0], v[1]))
            e["beta"].append(math.degrees(math.atan2(vy, vx) - math.atan2(v[1], v[0])))
            e["r"].append(r - v[2])
        for side in ("left", "right"):
            real = [q for q in (local(true, c) for c in sides[side]) if -4 < q[0] < 17 and abs(q[1]) < 12]
            for c in maps[k][side]:
                p = local(est, c)
                kind = "beside" if abs(p[0]) < 3.0 and abs(p[1]) < 6.0 else "ahead" if 8.0 < p[0] < 15.0 and abs(p[1]) < 6.0 else None
                if kind and real:
                    q = min(real, key=lambda q: math.dist(p, q))
                    if math.dist(p, q) < 1.5:
                        e[kind].append(p[1] - q[1])
    return {name: stats(v) for name, v in e.items()}


def main():
    cols = [("beside", "Beside [m]"), ("ahead", "Ahead [m]"), ("x", "Pose x [m]"), ("y", "Pose y [m]"),
            ("psi", "Heading [deg]"), ("v", "Speed [m/s]"), ("beta", "Slip angle [deg]"), ("r", "Yaw rate [rad/s]")]
    print("Absolute errors: median, 95%, max")
    print("| Run | " + " | ".join(c[1] for c in cols) + " |\n|" + "---|" * (len(cols) + 1))
    for root in sys.argv[1:]:
        for run in sorted(glob.glob(os.path.join(root, "*", "rep*"))):
            if os.path.isfile(os.path.join(run, "state.csv")):
                e = evaluate(run)
                print(f"| {'/'.join(run.split('/')[-2:])} | " + " | ".join(e[c[0]] for c in cols) + " |", flush=True)


if __name__ == "__main__":
    main()
