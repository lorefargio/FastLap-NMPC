#!/usr/bin/env python3
"""Draws the planner's track at chosen times from planner.csv (closed_loop_sim --trace).

plot_planner.py <dir>/planner.csv out.png 1.5 3.0 6.2     times [s]; none = the four worst jumps in length
"""
import csv
import math
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = defaultdict(lambda: defaultdict(list))
for r in csv.DictReader(open(sys.argv[1])):
    rows[float(r["time"])][r["kind"]].append((float(r["x"]), float(r["y"]), float(r["info"])))
times = sorted(rows)
last = {}
for t in times:  # Cones of the final map, as background
    last = rows[t]["cone"]
if len(sys.argv) > 3:
    pick = [min(times, key=lambda x: abs(x - float(a))) for a in sys.argv[3:]]
else:
    length = [sum(math.dist(a[:2], b[:2]) for a, b in zip(rows[t]["centre"], rows[t]["centre"][1:])) for t in times]
    pick = sorted(times[i] for i in sorted(range(1, len(times)), key=lambda i: -abs(length[i] - length[i - 1]))[:4])
fig, axes = plt.subplots(1, len(pick), figsize=(7 * len(pick), 7), squeeze=False)
for ax, t in zip(axes[0], pick):
    d = rows[t]
    ax.scatter(*zip(*[c[:2] for c in last]), s=8, c="lightgray")
    ax.scatter([c[0] for c in d["cone"]], [c[1] for c in d["cone"]], c=[c[2] for c in d["cone"]], cmap="coolwarm_r", vmin=-4, vmax=4, s=22)
    for kind, col in (("left", "tab:blue"), ("right", "goldenrod"), ("centre", "green")):
        if d[kind]:
            ax.plot([c[0] for c in d[kind]], [c[1] for c in d[kind]], "-", c=col, lw=1.2)
    x, y, psi = d["car"][0]
    ax.arrow(x, y, 3 * math.cos(psi), 3 * math.sin(psi), width=0.4, color="red")
    ax.set_title(f"t = {t:.2f}")
    ax.set_aspect("equal")
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=55)
