#!/usr/bin/env python3
"""
run_sim.py - headless PACSim runs judged by the official referee report.

Runs INSIDE the container (use scripts/dev.sh from the host).

  run_sim.py --tracks FSE23 --laps 2
  run_sim.py --tracks all --laps 2 --reps 3 --jobs 3 --label baseline
  run_sim.py --tracks FSG23 --controller pid --laps 3
  run_sim.py --tracks tune --chain perception      the car knows only the cones it has seen
  run_sim.py --tracks tune --actuators --fault actuators   rear motors and hydraulic brake, and their failures

Laps are counted from the simulator's own TF, not from the controller logs, so
the same yardstick applies to every controller. Lap times and cones come only
from PACSim's report-*.yaml: a run without a report is a FAILED run.
"""

import argparse
import csv
import glob
import gzip
import json
import math
import os
import random
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import yaml

from chains import CHAINS, SLAM, slam_topics

WS = os.environ.get("WS_DIR", "/workspace")
TRACK_DIR = os.path.join(WS, "pacsim", "tracks")
# Tuning is allowed on TUNE tracks only; HOLDOUT tracks are for validation.
TUNE = ["FSE23", "FSG21", "FSI24", "FSG23", "FSCZ24"]
HOLDOUT = ["FSE22", "FSG19", "FSO20", "FSS22_V1", "FSS22_V2"]
# Things that go wrong on the real car; kind:start:duration:period:value, see fault_injector.py.
# "missing" takes away that many cones in a row on the outside of the sharpest corner.
FAULTS = {
    "gap_0.5s": "gap:8:0.5:7:0",
    "gap_2s": "gap:8:2:15:0",
    "ghosts": "ghost:0:1e9:0:0.5",
    "jump": "jump:8:1:10:0.5",
    "slip": "slip:8:0.3:10:0.5",
    "frozen_slam": "freeze:25:1e9:0:0",
    "missing_1": "missing:1",
    "missing_2": "missing:2",
}
# Not faults, so not in "all": how much the planner needs the colours. bad_colour also takes 3% of the cones,
# others at every repetition, and gives them the class of the other side for good.
COLOURS = {"no_colour": "grey:0:1e9:0:0", "bad_colour": "swap:0:1e9:0:0.2"}
ALWAYS_WRONG = 0.03
# Of motors, brake and MPC, with --actuators. Parameters of actuator_sim_node, or where the MPC process is killed.
ACTUATOR_FAULTS = {
    "no_regen": "fault_start=15.0,fault_regen=false",
    "brake_-20%": "fault_brake_gain=0.8",
    "brake_+20%": "fault_brake_gain=1.2",
    "half_brake": "fault_start=15.0,fault_brake_gain=0.5",
    "no_brake": "fault_start=15.0,fault_brake_gain=0.0",
    "mpc_dead_straight": "kill:straight",
    "mpc_dead_corner": "kill:corner",
}
GROUPS = {"all": TUNE + HOLDOUT, "tune": TUNE, "holdout": HOLDOUT}
# Distance driven past the last lap so that the official gate always registers.
FINISH_MARGIN_M = 15.0
HOST_STALL_MS = 100.0
HOST_STALL_P99_MS = 20.0


def track_file(track):
    path = os.path.join(TRACK_DIR, f"{track}_dense_centerline.yaml")
    if not os.path.isfile(path):
        raise FileNotFoundError(path)
    return path


# --------------------------------------------------------------------------
# Worker: one simulation (own process, own ROS_DOMAIN_ID)
# --------------------------------------------------------------------------
def without_cones(path, count, out_dir):
    """Copy of a track where the outside of the sharpest corner lost some cones in a row."""
    with open(path) as f:
        data = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    best = None
    for side, sign in (("left", -1.0), ("right", 1.0)):  # A left turn has the right cones outside
        p = [c["position"][:2] for c in data["track"][side]]
        n = len(p)
        for i in range(8, n - 8):  # Not at the start line
            a, b, c = p[i - 3], p[i], p[(i + 3) % n]
            turn = math.remainder(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0]), 2 * math.pi)
            if best is None or sign * turn > best[0]:
                best = (sign * turn, side, i)
    _, side, i = best
    del data["track"][side][i - count // 2:i - count // 2 + count]
    path = os.path.join(out_dir, os.path.basename(path))
    with open(path, "w") as f:
        yaml.dump(data, f, Dumper=getattr(yaml, "CSafeDumper", yaml.SafeDumper))
    return path


def with_wrong_classes(path, share, seed, out_dir):
    """Copy of a track where some cones have the class of the other side, but stay where they are."""
    with open(path) as f:
        data = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    cones = data["track"]["left"] + data["track"]["right"]
    for c in random.Random(seed).sample(cones, round(share * len(cones))):
        c["class"] = {"blue": "yellow", "yellow": "blue"}.get(c["class"], c["class"])
    path = os.path.join(out_dir, os.path.basename(path))
    with open(path, "w") as f:
        yaml.dump(data, f, Dumper=getattr(yaml, "CSafeDumper", yaml.SafeDumper))
    return path


def place_of_kill(cl, s, length, where):
    """Index of the centerline where the MPC dies: start of the straightest 40 m, or of the sharpest 12 m."""
    def turn(i, ahead):
        total, j, n = 0.0, i, len(cl)
        while (s[j % n] - s[i]) % length < ahead and j < i + n:
            a, b, c = cl[j % n], cl[(j + 1) % n], cl[(j + 2) % n]
            total += abs(math.remainder(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0]), 2 * math.pi))
            j += 1
        return total
    step = range(0, len(cl), max(1, len(cl) // 300))
    return min(step, key=lambda i: turn(i, 40.0)) if where == "straight" else max(step, key=lambda i: turn(i, 12.0))


def worker(track, laps, out_dir, controller, params, wall_timeout, chain, fault, with_actuators, trace_planner, shadow, max_range, foxglove, bag):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from std_srvs.srv import Empty
    from tf2_msgs.msg import TFMessage

    with open(track_file(track)) as f:
        pts = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))["track"]["centerline_raw"]
    cl = [tuple(p["position"][:2]) for p in pts]
    if math.dist(cl[0], cl[-1]) < 0.05:
        cl.pop()
    n = len(cl)
    s = [0.0]
    for i in range(1, n):
        s.append(s[-1] + math.dist(cl[i - 1], cl[i]))
    length = s[-1] + math.dist(cl[-1], cl[0])

    os.makedirs(out_dir, exist_ok=True)
    spec, track_path = {**FAULTS, **COLOURS}.get(fault, fault), track_file(track)
    if fault == "bad_colour":
        track_path = with_wrong_classes(track_path, ALWAYS_WRONG, os.path.basename(out_dir), out_dir)  # repN
    if spec.startswith("missing"):
        track_path, spec = without_cones(track_path, int(spec.split(":")[1]), out_dir), ""
    cmd = ["ros2", "launch", "min_laptime_mpc", "benchmark.launch.py", f"controller:={controller}",
           f"chain:={chain}", f"track:={track_path}", f"log_dir:={out_dir}"]
    kill_at = None
    if with_actuators:
        cmd.append("actuators:=true")
        if fault in ACTUATOR_FAULTS:
            spec = ACTUATOR_FAULTS[fault]
            if spec.startswith("kill"):
                kill_at = place_of_kill(cl, s, length, spec.split(":")[1])
            else:
                cmd.append(f"actuator_fault:={spec}")
            spec = ""
    if spec:
        cmd.append(f"fault:={spec}")
    if trace_planner:
        cmd.append("trace_planner:=true")
    if shadow:
        cmd.append("shadow:=true")
    if foxglove:
        cmd.append("foxglove:=true")
    if max_range:
        cmd.append(f"max_range:={max_range}")
    if params:
        cmd.append(f"mpc_params:={params}")
    log = open(os.path.join(out_dir, "stdout.log"), "w")
    # New session: cleanup signals only this run's process group.
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    if bag:
        from foxglove_bag import RECORDED
        raw = os.path.join(out_dir, "bag")
        shutil.rmtree(raw, ignore_errors=True)
        recorder = subprocess.Popen(["ros2", "bag", "record", "-o", raw, *RECORDED], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    start_new_session=True)

    rclpy.init()
    node = Node("run_sim_referee")
    pose = {}

    def on_tf(msg):
        for t in msg.transforms:
            if t.header.frame_id == "map" and t.child_frame_id == "car":
                pose["xy"] = (t.transform.translation.x, t.transform.translation.y)
                pose["t"] = t.header.stamp.sec + 1e-9 * t.header.stamp.nanosec

    node.create_subscription(TFMessage, "/tf", on_tf, QoSProfile(depth=1))
    # What the chain tells the MPC, next to the truth: read by chain_error.py
    recorded, slam_map, slam_ms = [], {}, []
    if chain != "truth":
        from min_laptime_msgs.msg import TrackEstimate
        from geometry_msgs.msg import TwistWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy

        def record(name, header):
            f = open(os.path.join(out_dir, name), "w")
            f.write(header)
            recorded.append(f)
            return f

        stamp = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        yaw = lambda q: math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        f_truth, f_vel = record("truth.csv", "t,x,y,psi\n"), record("velocity.csv", "t,vx,vy,yaw_rate\n")
        f_state, f_track = record("state.csv", "t,x,y,psi,vx,vy,yaw_rate\n"), record("tracks.jsonl", "")

        def on_truth(msg):
            for t in msg.transforms:
                if t.header.frame_id == "map" and t.child_frame_id == "car":
                    p = t.transform.translation
                    f_truth.write(f"{stamp(t):.4f},{p.x:.4f},{p.y:.4f},{yaw(t.transform.rotation):.5f}\n")

        def on_velocity(msg):
            v = msg.twist.twist
            f_vel.write(f"{stamp(msg):.4f},{v.linear.x:.4f},{v.linear.y:.4f},{v.angular.z:.5f}\n")

        def on_state(msg):
            p, v = msg.pose.pose, msg.twist.twist
            f_state.write(f"{stamp(msg):.4f},{p.position.x:.4f},{p.position.y:.4f},{yaw(p.orientation):.5f},"
                          f"{v.linear.x:.4f},{v.linear.y:.4f},{v.angular.z:.5f}\n")

        def on_track(msg):
            xy = lambda points: [[round(p.x, 3), round(p.y, 3)] for p in points]
            f_track.write(json.dumps({"t": pose.get("t", 0.0), "closed": msg.closed, "centerline": xy(msg.centerline),
                                      "left": xy(msg.left), "right": xy(msg.right)}) + "\n")

        node.create_subscription(TFMessage, "/tf", on_truth, QoSProfile(depth=1))
        node.create_subscription(TwistWithCovarianceStamped, "/pacsim/velocity", on_velocity, QoSProfile(depth=1))
        node.create_subscription(TrackEstimate, "/planner/track", on_track,
                                 QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if chain in SLAM:
            from visualization_msgs.msg import MarkerArray
            topics = slam_topics(chain, spec)
            node.create_subscription(Odometry, topics["state"], on_state, QoSProfile(depth=1))
            node.create_subscription(MarkerArray, topics["cones"], lambda m: slam_map.update(cones=m), QoSProfile(depth=1))
            if "latency" in SLAM[chain]:
                from std_msgs.msg import Float64
                node.create_subscription(Float64, SLAM[chain]["latency"], lambda m: slam_ms.append(m.data), QoSProfile(depth=10))
    finish = node.create_client(Empty, "/pacsim/finish_signal")

    idx, last_s, driven, last_move_t, status = None, None, 0.0, None, "TIMEOUT"
    killed_t = None
    t0 = time.time()
    while time.time() - t0 < wall_timeout:
        for _ in range(5 if recorded else 1):
            rclpy.spin_once(node, timeout_sec=0.5)
        if proc.poll() is not None:
            status = "SIM_EXITED"
            break
        if "xy" not in pose:
            continue
        x, y = pose["xy"]
        cand = range(n) if idx is None else [(idx + o) % n for o in range(-60, 61)]
        idx = min(cand, key=lambda i: (cl[i][0] - x) ** 2 + (cl[i][1] - y) ** 2)
        if last_s is not None:
            ds = (s[idx] - last_s + 0.5 * length) % length - 0.5 * length
            driven += ds
            if last_move_t is None or abs(ds) > 1e-3:
                last_move_t = pose["t"]
            elif pose["t"] - last_move_t > 8.0:
                status = "STUCK"
                break
        last_s = s[idx]
        if kill_at is not None and driven > length + 5.0 and (s[idx] - s[kill_at]) % length < 12.0:
            pids = subprocess.run(["pgrep", "-g", str(proc.pid), "-f", "mpc_pacsim_node"], capture_output=True, text=True).stdout.split()
            for pid in pids:
                os.kill(int(pid), signal.SIGKILL)
            killed_t, kill_at = pose["t"], None
        if driven >= laps * length + FINISH_MARGIN_M and killed_t is None:
            status = "OK"
            break
        time.sleep(0.01)

    slam_mb = peak_memory(proc.pid, SLAM[chain]["process"]) if chain in SLAM else None
    if proc.poll() is None and finish.wait_for_service(timeout_sec=2.0):
        fut = finish.call_async(Empty.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
    for sig, wait in ((None, 6.0), (signal.SIGINT, 6.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 3.0)):
        if sig is not None:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
        try:
            proc.wait(timeout=wait)
            break
        except subprocess.TimeoutExpired:
            continue
    if bag:
        os.killpg(recorder.pid, signal.SIGINT)
        recorder.wait(timeout=30)
        subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "foxglove_bag.py"),
                        raw, os.path.join(out_dir, f"{track}.db3")] + ["--grey"] * (fault == "no_colour"), check=True)
        shutil.rmtree(raw)
    log.close()
    for f in recorded:
        f.close()
    node.destroy_node()
    rclpy.shutdown()

    result = summarize(out_dir, track, laps, status)
    if with_actuators:
        result.update(actuator_figures(os.path.join(out_dir, "actuators.csv"), killed_t if killed_t is not None else 15.0 if fault == "no_brake" else None))
    if chain in SLAM:
        result.update(slam_figures(out_dir, track_path, slam_map.get("cones"), slam_ms), slam_peak_mb=slam_mb, shadow=shadow)
    result.update(actuators=with_actuators, controller=controller, chain=chain, fault=fault, driven_m=round(driven, 1), track_length_m=round(length, 1))
    with open(os.path.join(out_dir, "result.json"), "w") as f:
        json.dump(result, f, indent=2)


def peak_memory(group, name):
    """Largest resident memory so far [MB] of the process of this run whose command contains name."""
    pids = subprocess.run(["pgrep", "-g", str(group), "-f", f"/{name}( |$)"], capture_output=True, text=True).stdout.split()
    peaks = []
    for pid in pids:
        try:
            with open(f"/proc/{pid}/status") as f:
                peaks += [int(line.split()[1]) / 1024 for line in f if line.startswith("VmHWM")]
        except OSError:
            pass
    return max(peaks, default=None)  # None: the SLAM is dead


def slam_figures(out_dir, track_path, markers, scans):
    """Landmarks against true cones, and time per scan: of all scans if published, else from the log, one scan in ten."""
    with open(track_path) as f:
        t = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))["track"]
    cones = [c["position"][:2] for side in ("left", "right", "time_keeping", "unknown") for c in t.get(side) or []]
    landmarks = [(k.pose.position.x, k.pose.position.y) for k in markers.markers if k.action == 0] if markers else []
    with open(os.path.join(out_dir, "landmarks.json"), "w") as f:
        json.dump(landmarks, f)
    with open(os.path.join(out_dir, "stdout.log"), errors="replace") as f:
        log = f.read()
    longest = [float(x) for x in re.findall(r"SLAM Tot.*?Max: ([\d.]+)ms", log)[-1:]] or scans
    scans = scans or [float(x) for x in re.findall(r"SLAM Tot: ([\d.]+)ms", log)]
    return {"landmarks": len(landmarks), "true_cones": len(cones), "slam_p50_ms": percentile(scans, 0.5),
            "slam_p99_ms": percentile(scans, 0.99), "slam_max_ms": max(longest, default=None)}


def actuator_figures(path, fault_t):
    """Balance reached at the wheels, grip each axle needs, and distance covered after a failure."""
    CG_HEIGHT = 0.28  # Assumed [m]
    with open(path) as f:
        rows = [{k: float(v) for k, v in x.items()} for x in csv.DictReader(f) if x.get("rear")]
    with open(os.path.join(WS, "Min_laptime_MPC", "config", "mpc_params.yaml")) as f:
        p = yaml.safe_load(f)["mpc_controller"]["ros__parameters"]
    m, lf, lr = p["vehicle_mass"], p["lf"], p["lr"]
    share, front_use, rear_use = [], [], []
    for r in rows:
        total = r["front"] + r["rear"]
        if total > -200.0:
            continue
        share.append(r["front"] / total)
        down = 0.5 * p["air_density"] * p["lift_area"] * r["v"] ** 2
        load_f = m * 9.81 * lr / (lf + lr) + 0.5 * down - total * CG_HEIGHT / (lf + lr)
        load_r = max(1.0, m * 9.81 + down - load_f)
        front_use.append(math.hypot(r["front"], m * r["a_lat"] * lr / (lf + lr)) / load_f)
        rear_use.append(math.hypot(r["rear"], m * r["a_lat"] * lf / (lf + lr)) / load_r)
    out = {"front_share_min": min(share, default=None), "front_share_p50": percentile(share, 0.5),
           "front_use_p99": percentile(front_use, 0.99), "rear_use_p99": percentile(rear_use, 0.99)}
    if fault_t is not None:
        after = [r for r in rows if r["t"] >= fault_t]
        if fault_t == 15.0:  # The failure shows when the brake is asked for
            first = next((i for i, r in enumerate(after) if r["brake_command"] > 200.0), len(after))
            after = after[first:]
        out["stop_from"] = after[0]["v"] if after else None
        out["stop_distance"] = sum(max(0.0, a["v"]) * (b["t"] - a["t"]) for a, b in zip(after, after[1:]))
        out["final_speed"] = after[-1]["v"] if after else None
    return out


def percentile(vals, p):
    return sorted(vals)[min(len(vals) - 1, int(p * len(vals)))] if vals else None


def summarize(out_dir, track, laps, status):
    r = {"track": track, "status": status, "laps": [], "doo": None, "oc": None}
    reports = sorted(glob.glob(os.path.join(out_dir, "report-*.yaml")))
    if len(reports) != 1:
        r["status"] = f"NO_REPORT({status})" if not reports else f"{len(reports)}_REPORTS"
        return r
    with open(reports[0]) as f:
        rep = yaml.safe_load(f)["report"]
    if os.path.basename(rep["track_file"]) != os.path.basename(track_file(track)):
        r["status"] = "WRONG_TRACK"
        return r
    r["laps"] = [round(l["lap"]["time"], 3) for l in rep.get("laps") or []]
    reasons = [p["penalty"]["reason"] for p in rep.get("penalties") or []]
    r["doo"], r["oc"] = reasons.count("doo"), reasons.count("oc")
    r["other_penalties"] = [x for x in reasons if x not in ("doo", "oc")]
    if status == "OK" and len(r["laps"]) < laps:
        r["status"] = "LAPS_MISSING"

    timing = os.path.join(out_dir, "mpc_timing.csv")
    if os.path.isfile(timing):
        with open(timing) as f:
            loop = [float(x["total_loop_ms"]) for x in csv.DictReader(f) if x.get("solver_status")]
        r.update(loop_p99_ms=percentile(loop, 0.99), loop_max_ms=max(loop, default=None),
                 overruns=sum(x > 10.0 for x in loop))
        # The solver has a bounded iteration count: such cycles mean the host stalled, so
        # the run measured the machine and has to be repeated.
        if loop and (max(loop) > HOST_STALL_MS or r["loop_p99_ms"] > HOST_STALL_P99_MS):
            r["status"] = f"HOST_OVERLOAD({r['status']})"
    tele = os.path.join(out_dir, "mpc_telemetry.csv")
    if os.path.isfile(tele):
        with open(tele) as f:
            rows = [x for x in csv.DictReader(f) if x.get("error_pred_v")]
        r["solver_fail"] = sum(float(x["solver_status"]) != 0 for x in rows)
        r["v_max"] = max((float(x["v"]) for x in rows), default=None)
        with open(tele, "rb") as src, gzip.open(tele + ".gz", "wb") as dst:
            shutil.copyfileobj(src, dst)
        os.remove(tele)
        # Subsets of the telemetry file.
        for name in ("mpc_state.csv", "mpc_control.csv", "mpc_detailed.csv"):
            path = os.path.join(out_dir, name)
            if os.path.isfile(path):
                os.remove(path)
    return r


# --------------------------------------------------------------------------
# Orchestrator
# --------------------------------------------------------------------------
def table(results):
    out = ["| Track | Rep | Status | Laps [s] | Cones | OC | v max [m/s] | loop p99 / max [ms] | >10 ms |",
           "|---|---|---|---|---|---|---|---|---|"]
    fmt = lambda v, d=1: "-" if v is None else f"{v:.{d}f}"
    for r in results:
        out.append(f"| {r['track']} | {r['rep']} | {r['status']} | {' / '.join(f'{x:.2f}' for x in r['laps']) or '-'} "
                   f"| {'-' if r['doo'] is None else r['doo']} | {'-' if r['oc'] is None else r['oc']} "
                   f"| {fmt(r.get('v_max'))} | {fmt(r.get('loop_p99_ms'))} / {fmt(r.get('loop_max_ms'))} "
                   f"| {r.get('overruns', '-')} |")
    return "\n".join(out)


def actuator_table(results):
    """Tyre use: friction coefficient the axle needs, p99 while braking, with an assumed CG height."""
    out = ["| Track | Rep | Front share min / p50 | Tyre use front / rear | After the failure: from [m/s], in [m], end [m/s] |", "|---|---|---|---|---|"]
    fmt = lambda v, d=2: "-" if v is None else f"{v:.{d}f}"
    for r in results:
        g = lambda k, d=2: fmt(r.get(k), d)
        out.append(f"| {r['track']} | {r['rep']} | {g('front_share_min')} / {g('front_share_p50')} | {g('front_use_p99')} / {g('rear_use_p99')} "
                   f"| {g('stop_from', 1)}, {g('stop_distance', 1)}, {g('final_speed', 1)} |")
    return "\n".join(out)


def slam_table(results):
    out = ["| Track | Rep | Landmarks / true cones | SLAM per scan p50 / p99 / max [ms] | SLAM peak memory [MB] |", "|---|---|---|---|---|"]
    fmt = lambda v: "-" if v is None else f"{v:.0f}"
    for r in results:
        out.append(f"| {r['track']} | {r['rep']} | {r.get('landmarks', '-')} / {r.get('true_cones', '-')} "
                   f"| {fmt(r.get('slam_p50_ms'))} / {fmt(r.get('slam_p99_ms'))} / {fmt(r.get('slam_max_ms'))} | {fmt(r.get('slam_peak_mb'))} |")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tracks", nargs="+", default=["FSE23"], help="names, or all | tune | holdout")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--reps", type=int, default=1)
    ap.add_argument("--jobs", type=int, default=1, help=">1 distorts timing figures")
    ap.add_argument("--controller", choices=["mpc", "pid"], default="mpc")
    ap.add_argument("--chain", choices=CHAINS, default="truth",
                    help="where the MPC gets track and state from, see launch/benchmark.launch.py")
    ap.add_argument("--fault", nargs="+", default=[""], 
                    help=f"with a chain: all, or {', '.join([*FAULTS, *COLOURS])}; with --actuators: actuators, or {', '.join(ACTUATOR_FAULTS)}".replace("%", "%%"))
    ap.add_argument("--actuators", action="store_true", help="rear motors and hydraulic brake instead of four ideal torques")
    ap.add_argument("--shadow", action="store_true", help="with a chain: it runs and is recorded, the MPC drives on exact data")
    ap.add_argument("--max-range", type=float, default=0.0, help="with a SLAM: farthest detection the planner uses [m], default 15")
    ap.add_argument("--trace-planner", action="store_true", help="record the input of the planner, for build/cone_track_planner/replay_planner")
    ap.add_argument("--foxglove", action="store_true", help="show the runs live, one at a time: open dev.sh foxglove in another terminal")
    ap.add_argument("--bag", action="store_true", help="save <track>.db3 in the folder of the run, to replay in Foxglove")
    ap.add_argument("--params", default="", help="alternative mpc_params.yaml")
    ap.add_argument("--label", default=time.strftime("run_%Y%m%d_%H%M%S"))
    ap.add_argument("--worker", help=argparse.SUPPRESS)
    a = ap.parse_args()

    timeout = 45.0 + 60.0 * a.laps
    if a.worker:
        worker(a.tracks[0], a.laps, a.worker, a.controller, a.params, timeout, a.chain, a.fault[0], a.actuators, a.trace_planner, a.shadow, a.max_range, a.foxglove, a.bag)
        return 0

    tracks = [t for name in a.tracks for t in GROUPS.get(name, [name])]
    for t in tracks:
        track_file(t)
    root = os.path.join(WS, "test_results", a.label)
    if os.path.exists(root):
        sys.exit(f"{root} already exists: choose another --label")
    faults = list(FAULTS) if a.fault == ["all"] else a.fault
    if a.fault == ["actuators"]:
        faults = list(ACTUATOR_FAULTS)
    if any(f in ACTUATOR_FAULTS for f in faults) and not a.actuators:
        ap.error("these faults need --actuators")
    if any(f and f not in ACTUATOR_FAULTS for f in faults) and a.chain == "truth":
        ap.error("faults act on the chain: choose --chain perception, slam or graph_slam")
    todo = [(t, r, x) for x in faults for r in range(1, a.reps + 1) for t in tracks]

    on_air = threading.Lock()  # The bridge has one port: with several runs at once, one of them has it

    def run(job):
        i, (t, rep, fault) = job
        out = os.path.join(root, fault, t, f"rep{rep}")
        # Unique DDS domain per concurrent run; 0 is left to interactive use.
        env = dict(os.environ, ROS_DOMAIN_ID=str(10 + i % 80), ROS_LOCALHOST_ONLY="1")
        cmd = [sys.executable, os.path.abspath(__file__), "--worker", out, "--tracks", t, "--laps", str(a.laps),
               "--controller", a.controller, "--chain", a.chain, "--params", a.params, "--fault", fault] + ["--actuators"] * a.actuators + ["--trace-planner"] * a.trace_planner + ["--shadow"] * a.shadow + ["--max-range", str(a.max_range)]
        shown = a.foxglove and on_air.acquire(blocking=False)
        try:
            p = subprocess.run(cmd + ["--foxglove"] * shown + ["--bag"] * a.bag, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        finally:
            if shown:
                on_air.release()
        try:
            with open(os.path.join(out, "result.json")) as f:
                res = json.load(f)
        except OSError:
            res = {"track": t, "status": "WORKER_ERROR", "laps": [], "doo": None, "oc": None, "error": p.stdout[-2000:]}
            print(res["error"], file=sys.stderr)
        res["rep"], res["fault"] = f"{fault} {rep}".strip(), fault
        print(f"[{t} {res['rep']}] {res['status']} laps={res['laps']} doo={res['doo']} oc={res['oc']}", flush=True)
        return res

    with ThreadPoolExecutor(a.jobs) as ex:
        results = list(ex.map(run, enumerate(todo)))
    results.sort(key=lambda r: (faults.index(r["fault"]), tracks.index(r["track"]), r["rep"]))
    md = f"# {a.label} ({a.controller}, chain {a.chain}{', shadow' * a.shadow}, {a.laps} laps, jobs={a.jobs})\n\n{table(results)}\n"
    if a.actuators:
        md += f"\n{actuator_table(results)}\n"
    if a.chain in SLAM:
        md += f"\n{slam_table(results)}\n"
    with open(os.path.join(root, "summary.md"), "w") as f:
        f.write(md)
    with open(os.path.join(root, "summary.json"), "w") as f:
        json.dump(results, f, indent=2)
    print("\n" + md)
    return 0 if all(r["status"] == "OK" and r["doo"] == 0 and r["oc"] == 0 for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
