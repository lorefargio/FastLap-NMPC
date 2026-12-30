#!/usr/bin/env python3
"""
robustness.py - the offline simulator on every track, with a plant that differs from the model.

  dev.sh robust [--tracks all] [--set name=value,...] [--actuators]

--actuators: rear motors and hydraulic brake, plus the scenarios in which they differ from actuators.yaml.

Exit code 0 only if every run finishes with 0 cones.
"""

import argparse
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

SIM = "/workspace/install/min_laptime_mpc/lib/min_laptime_mpc/closed_loop_sim"
LINE = re.compile(r"^(\S+)\s+(\S+)\s+laps(.*?)\s+doo=(\d+)\s+clear=(\S+).*max=(\S+) ms\s+fail=(\d+)")
SCENARIOS = {
    "nominal": "",
    "grip -15%": "--grip 0.85",
    "mass +10%": "--mass 1.1",
    "mass -10%": "--mass 0.9",
    "delay +20 ms": "--delay 0.02",
    "state noise": "--noise 1",
    "all adverse": "--grip 0.85 --mass 1.1 --delay 0.02 --noise 1",
}
BRAKE_SCENARIOS = {
    "brake delay +40 ms": "--brake-delay 0.04",
    "brake delay +80 ms": "--brake-delay 0.08",
    "brake lag +60 ms": "--brake-lag 0.06",
    "brake gain -20%": "--brake-gain 0.8",
    "brake gain +20%": "--brake-gain 1.2",
    "worn pads -20% (not measured)": "--pads 0.8",
    "pads +20% (not measured)": "--pads 1.2",
    "no regeneration": "--regen 0",
    "grip -15%, brake +40 ms, pads -20%": "--grip 0.85 --brake-delay 0.04 --pads 0.8",
}
GROUPS = {"tune": "FSE23,FSG21,FSI24,FSG23,FSCZ24", "holdout": "FSE22,FSG19,FSO20,FSS22_V1,FSS22_V2"}
GROUPS["all"] = GROUPS["tune"] + "," + GROUPS["holdout"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tracks", default="all")
    ap.add_argument("--set", default="")
    ap.add_argument("--actuators", action="store_true")
    ap.add_argument("--jobs", type=int, default=10)
    a = ap.parse_args()
    scenarios = {**SCENARIOS, **(BRAKE_SCENARIOS if a.actuators else {})}
    tracks = GROUPS.get(a.tracks, a.tracks).split(",")

    def run(job):
        scenario, track = job
        cmd = [SIM, "--track", track, *scenarios[scenario].split(), "--actuators", str(int(a.actuators))] + (["--set", a.set] if a.set else [])
        out = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
        m = next((LINE.match(x) for x in out.splitlines() if LINE.match(x)), None)
        if not m:
            return scenario, track, "ERROR " + out.strip()[-80:], 0.0, 0, 9.0, 0
        laps = [float(x) for x in m[3].split()]
        return scenario, track, m[2], laps[1] if len(laps) > 1 else 0.0, int(m[4]), float(m[5]), int(m[7])

    with ThreadPoolExecutor(a.jobs) as ex:
        res = list(ex.map(run, [(s, t) for s in scenarios for t in tracks]))
    print("| Scenario | Lap 2, sum [s] | Cones | Min clearance [m] | Solver failures | Where |\n|---|---|---|---|---|---|")
    ok = True
    for s in scenarios:
        rows = [r for r in res if r[0] == s]
        bad = [f"{r[1]}:{r[4]}" + ("" if r[2] == "OK" else f" {r[2]}") for r in rows if r[4] or r[2] != "OK"]
        ok = ok and not bad
        print(f"| {s} | {sum(r[3] for r in rows):.1f} | {sum(r[4] for r in rows)} | {min(r[5] for r in rows):+.2f} | "
              f"{sum(r[6] for r in rows)} | {' '.join(bad)} |")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
