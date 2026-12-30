#!/usr/bin/env python3
"""
colours.py - what the planner loses without the colour of the cones, or with colours that are often wrong.

  dev.sh colours [--tracks all] [--seeds 10] [--scale] [--out file.json]

Offline simulator with --chain perception: the car knows only the cones it has seen. In every condition the
three cases get the same detections, misses and noise, seed by seed: only the colours differ.
--scale: nominal condition only, with more and more wrong colours.
"""

import argparse
import json
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor

SIM = "/workspace/install/min_laptime_mpc/lib/min_laptime_mpc/closed_loop_sim"
CASES = {"colour": "", "bad colour": "--colour-swap 0.2 --colour-wrong 0.03", "no colour": "--colours 0"}
CONDITIONS = {
    "nominal": "",
    "short sight": "--range 15 --misses 4",
    "1 cone missing": "--missing 1",
    "2 cones missing": "--missing 2",
    "false cones": "--ghosts 0.5",
    "noise x3": "--cone-noise 3",
}
SCALE = {f"swap {s:.0%}, wrong {w:.0%}": f"--colour-swap {s} --colour-wrong {w}" for w in (0.0, 0.03, 0.06) for s in (0.0, 0.1, 0.2, 0.3)}
GROUPS = {"tune": "FSE23,FSG21,FSI24,FSG23,FSCZ24", "holdout": "FSE22,FSG19,FSO20,FSS22_V1,FSS22_V2"}
GROUPS["all"] = GROUPS["tune"] + "," + GROUPS["holdout"]
RUN = re.compile(r"^(\S+)\s+(\S+)\s+laps(.*?)\s+doo=(\d+)\s+clear=(\S+)")
PLAN = re.compile(r"planner: closed@(\S+)m cones (\d+)/(\d+) wrong=(\d+) \(near (\d+)\) stray=(\d+) offset max=(\S+) lap max=(\S+) p90=(\S+)"
                  r"\s+ahead p5=(\S+) p50=(\S+) m\s+(\S+) ms")
PLAN_KEYS = ("closed_at", "cones", "true_cones", "wrong", "wrong_near", "stray", "offset_max", "lap_offset_max", "lap_offset_p90",
             "ahead_p5", "ahead_p50", "ms")


def run(job):
    condition, case, options, track, seed = job
    out = subprocess.run([SIM, "--track", track, "--chain", "perception", "--seed", str(seed), *options.split()],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
    r = dict(condition=condition, case=case, track=track, seed=seed, status="ERROR", laps=[], doo=0, clear=0.0)
    for line in out.splitlines():
        if m := RUN.match(line):
            r.update(status=m[2], laps=[float(x) for x in m[3].split()], doo=int(m[4]), clear=float(m[5]))
        if m := PLAN.search(line):
            r.update(zip(PLAN_KEYS, map(float, m.groups())))
    if r["status"] == "ERROR":
        r["error"] = out[-300:]
    return r


def mean(x):
    x = [v for v in x if v is not None]
    return sum(x) / len(x) if x else float("nan")


def row(name, rs, everyone):
    """everyone: (track, seed) finished in all the cases, the only ones whose times compare."""
    ok = [r for r in rs if r["status"] == "OK"]
    paired = [r for r in ok if (r["track"], r["seed"]) in everyone]
    return (f"| {name} | {len(ok)}/{len(rs)} | {sum(r['doo'] for r in rs)} | {mean(r['laps'][0] for r in paired):.2f} | "
            f"{mean(r['laps'][1] for r in paired):.2f} | {sum(r.get('wrong_near', 0) > 0 for r in rs)} | {sum(r.get('wrong', 0) > 0 for r in rs)} | "
            f"{mean(r.get('lap_offset_p90') for r in paired):.2f} | {mean(r.get('ahead_p50') for r in rs):.1f} | {mean(r.get('ahead_p5') for r in rs):.1f} | "
            f"{mean(r.get('closed_at') for r in paired):.0f} | {max(r.get('ms', 0) for r in rs):.1f} |")


HEAD = ("| {} | Runs finished | Cones hit | Lap 1 [s] | Lap 2 [s] | Runs with a wrong side within 15 m | anywhere | Centerline error p90 [m] | "
        "Known ahead p50 [m] | p5 [m] | Lap closed at [m] | Planner max [ms] |\n|" + "---|" * 12)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tracks", default="all")
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--scale", action="store_true")
    ap.add_argument("--conditions", default=",".join(CONDITIONS))
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    tracks = GROUPS.get(a.tracks, a.tracks).split(",")
    cases = {**SCALE, "no colour": CASES["no colour"]} if a.scale else CASES
    conditions = ["nominal"] if a.scale else a.conditions.split(",")
    jobs = [(c, k, f"{CONDITIONS[c]} {o}", t, s) for c in conditions for k, o in cases.items() for t in tracks for s in range(1, a.seeds + 1)]
    with ThreadPoolExecutor(a.jobs) as ex:
        res = list(ex.map(run, jobs))
    if a.out:
        with open(a.out, "w") as f:
            json.dump(res, f)

    def section(title, first, groups):
        print(f"\n## {title}\n\n{HEAD.format(first)}")
        for name, rs in groups:
            done = [{(r["track"], r["seed"]) for r in rs if r["case"] == k and r["status"] == "OK"} for k in cases]
            for k in cases:
                print(row(f"{name}{k}", [r for r in rs if r["case"] == k], set.intersection(*done)))

    for c in conditions:
        section(f"{c}, {len(tracks)} tracks x {a.seeds} seeds", "Case", [("", [r for r in res if r["condition"] == c])])
    if not a.scale:
        section("nominal, track by track", "Track, case", [(f"{t}, ", [r for r in res if r["condition"] == conditions[0] and r["track"] == t]) for t in tracks])
    print("\nNot finished or with cones:")
    for r in res:
        if r["status"] != "OK" or r["doo"]:
            print(f"  {r['condition']} | {r['case']} | {r['track']} seed {r['seed']}: {r['status']} doo={r['doo']} laps={r['laps']} {r.get('error', '')}")


if __name__ == "__main__":
    main()
