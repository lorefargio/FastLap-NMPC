#!/usr/bin/env python3
"""
identify_model.py <trace dir> - fits the tyre parameters of the prediction model.

Input: truth.csv files with time, vx, vy, ax, yaw_rate, delta, a_cmd (closed_loop_sim --trace,
or a vehicle log with the same columns). Run it with the project's venv (needs numpy).
"""

import csv
import glob
import math
import os
import sys

import numpy as np
import yaml

with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "mpc_params.yaml")) as _f:
    _P = yaml.safe_load(_f)["mpc_controller"]["ros__parameters"]
LR = _P["lr"]
L = _P["lf"] + LR


def lag(u, dt, tau):
    y, out = u[0], []
    k = 1.0 - math.exp(-dt / tau)
    for x in u:
        y += (x - y) * k
        out.append(y)
    return np.array(out)


def main():
    for path in sorted(glob.glob(os.path.join(sys.argv[1], "*", "truth.csv"))):
        with open(path) as f:
            rows = list(csv.DictReader(f))
        d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
        dt = float(np.median(np.diff(d["time"])))
        v, r = np.hypot(d["vx"], d["vy"]), d["yaw_rate"]
        fast, a_lat = v > 6.0, v * r

        slip = np.arctan(LR / L * np.tan(d["delta"])) - np.arctan2(d["vy"], d["vx"])
        k_beta = (slip[fast] @ a_lat[fast]) / (a_lat[fast] @ a_lat[fast])

        best = (9e9, 0.0, 0.0)
        for tau in np.arange(0.02, 0.16, 0.005):
            for k_us in np.arange(-0.0005, 0.0021, 0.0001):
                model = lag(v * np.tan(d["delta"]) / (L + k_us * v**2), dt, tau)
                e = float(np.sqrt(np.mean((r - model)[fast] ** 2)))
                best = min(best, (e, tau, k_us))

        true = d["ax"] + r * d["vy"]
        # Straights only: in corners the steered front tyres add 0.5-1 m/s^2 of drag
        steady = (np.abs(a_lat) < 3.0) & np.array([i >= 5 and np.ptp(d["a_cmd"][i - 5:i + 1]) < 0.15 for i in range(len(v))])
        ratios = []
        for name, m in (("drive", d["a_cmd"] > 1.5), ("brake", d["a_cmd"] < -1.5)):
            m = m & steady
            ratios.append(f"{name} {np.median(true[m] / d['a_cmd'][m]):.2f}" if m.sum() > 20 else f"{name} -")
        print(f"{os.path.basename(os.path.dirname(path)):9s} slip_per_lat_accel={k_beta:.4f}  yaw_time_constant={best[1]:.3f}  "
              f"understeer_gradient={best[2]:.4f}  (yaw rms {best[0]:.3f} rad/s)  true/commanded accel: {'  '.join(ratios)}")


if __name__ == "__main__":
    main()
