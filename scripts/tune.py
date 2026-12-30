#!/usr/bin/env python3
"""
tune.py - random local search of mpc_params.yaml values on the offline simulator.

  dev.sh tune --vary w_steering_rate=0.05:4:log safety_margin=0.15:0.35 --iters 60

Uses the TUNE tracks only. Cones dominate the score, then the smallest cone clearance
below --clear, then the sum of the second laps. Prints the best set found: nothing is
written to the configuration.
"""

import argparse
import math
import os
import random
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor

SIM = "/workspace/install/min_laptime_mpc/lib/min_laptime_mpc/closed_loop_sim"
LINE = re.compile(r"^(\S+)\s+(\S+)\s+laps(.*?)\s+doo=(\d+)\s+clear=(\S+)")


def evaluate(values, a):
    sets = ",".join(f"{k}={v:.6g}" for k, v in values.items())
    score, laps_sum, cones, clear = 0.0, 0.0, 0, 9.0
    for extra in a.scenario:
        cmd = [SIM, "--track", a.tracks, "--laps", "2", "--jobs", "1", *extra.split()]
        if sets:
            cmd += ["--set", sets]
        out = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
        for line in out.splitlines():
            m = LINE.match(line)
            if not m:
                score += 1000.0
                continue
            laps = [float(x) for x in m[3].split()]
            if m[2] != "OK" or len(laps) < 2:
                score += 300.0 - 100.0 * len(laps)
                continue
            doo, c = int(m[4]), float(m[5])
            laps_sum += laps[1]
            cones += doo
            clear = min(clear, c)
            score += laps[1] + 5.0 * doo + 20.0 * max(0.0, a.clear - c)
    return score, laps_sum / len(a.scenario), cones, clear


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vary", nargs="+", required=True, help="name=min:max[:log]")
    ap.add_argument("--fix", nargs="*", default=[], help="name=value, also the starting point of a varied one")
    ap.add_argument("--iters", type=int, default=60)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--tracks", default="tune")
    ap.add_argument("--clear", type=float, default=0.08, help="wanted cone clearance [m]")
    ap.add_argument("--scenario", nargs="+", default=[""], help='simulator options, e.g. "" "--grip 0.85"')
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    fixed = {k: float(v) for k, v in (x.split("=") for x in a.fix)}
    space = {}
    for item in a.vary:
        name, spec = item.split("=")
        lo, hi, *log = spec.split(":")
        space[name] = (float(lo), float(hi), bool(log))

    def draw(name, around, width):
        lo, hi, log = space[name]
        f = (lambda x: math.log(x)) if log else (lambda x: x)
        g = math.exp if log else (lambda x: x)
        if around is None:
            return g(rng.uniform(f(lo), f(hi)))
        return g(min(max(rng.gauss(f(around), width * (f(hi) - f(lo))), f(lo)), f(hi)))

    best = None
    start = {n: fixed[n] for n in space if n in fixed}
    with ThreadPoolExecutor(a.jobs) as ex:
        done = 0
        while done < a.iters:
            explore = done < a.iters * 0.4
            batch = []
            for i in range(min(a.jobs, a.iters - done)):
                c = dict(fixed)
                for n in space:
                    if best is None and i == 0 and n in start:
                        c[n] = start[n]
                    elif best is None or (explore and i % 2):
                        c[n] = draw(n, None, 0)
                    else:
                        c[n] = draw(n, best[1][n], 0.15 if explore else 0.06) if rng.random() < 0.7 else best[1][n]
                batch.append(c)
            for c, r in zip(batch, ex.map(lambda v: evaluate(v, a), batch)):
                if best is None or r[0] < best[0][0]:
                    best = (r, c)
                    print(f"[{done:3d}] score {r[0]:8.2f}  laps {r[1]:7.2f}  cones {r[2]:3d}  clear {r[3]:+.3f}  "
                          + " ".join(f"{n}={c[n]:.4g}" for n in space), flush=True)
            done += len(batch)
    print("--set " + ",".join(f"{k}={v:.4g}" for k, v in best[1].items()))


if __name__ == "__main__":
    main()
