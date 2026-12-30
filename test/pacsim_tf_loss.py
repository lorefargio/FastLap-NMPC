#!/usr/bin/env python3
"""
pacsim_tf_loss.py - the real node against PACSim, with the pose cut off while driving.

/tf reaches the controller through a relay that stops after --cut seconds of simulated time.
Passes if the car comes to a standstill. Run inside the container:

  dev.sh exec python3 Min_laptime_MPC/test/pacsim_tf_loss.py
"""

import argparse
import os
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_share_directory as share
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser()
ap.add_argument("--track", default="FSI24")
ap.add_argument("--cut", type=float, default=6.0)
a = ap.parse_args()
os.environ.setdefault("ROS_DOMAIN_ID", "95")
os.environ["ROS_LOCALHOST_ONLY"] = "1"

out = tempfile.mkdtemp(prefix="tf_loss_")
pac, mpc = share("pacsim"), share("min_laptime_mpc")
sim_cmd = ["ros2", "run", "pacsim", "pacsim_node", "--ros-args", "-r", "__ns:=/pacsim", "-p", "use_sim_time:=true",
           "-p", f"track_name:=/workspace/pacsim/tracks/{a.track}_dense_centerline.yaml", "-p", f"grip_map_path:={pac}/tracks/gripMap.yaml",
           "-p", "track_frame:=map", "-p", "realtime_ratio:=1.0", "-p", f"report_file_dir:={out}", "-p", "discipline:=trackdrive"]
for key, name in (("main_config", "mainConfig"), ("perception_config", "perception"), ("sensors_config", "sensors"),
                  ("vehicle_model_config", "vehicleModel"), ("lidar_config", "lidar")):
    sim_cmd += ["-p", f"{key}_path:={pac}/config/{name}.yaml"]
mpc_cmd = ["ros2", "run", "min_laptime_mpc", "mpc_pacsim_node", "--ros-args", "-r", "__node:=mpc_controller", "-r", "/tf:=/tf_relay",
           "--params-file", f"{mpc}/config/mpc_params.yaml", "-p", "use_sim_time:=true", "-p", f"log_dir:={out}"]

rclpy.init()
node = Node("tf_relay")
pub = node.create_publisher(TFMessage, "/tf_relay", 10)
state = {"t": 0.0, "t0": None, "v": 0.0, "cut": None}


def on_tf(msg):
    state["t"] = msg.transforms[0].header.stamp.sec + 1e-9 * msg.transforms[0].header.stamp.nanosec
    if state["cut"] is None:
        pub.publish(msg)


def on_vel(msg):
    state["v"] = msg.twist.twist.linear.x
    if state["t0"] is None and state["v"] > 1.0:
        state["t0"] = state["t"]


node.create_subscription(TFMessage, "/tf", on_tf, 10)
node.create_subscription(TwistWithCovarianceStamped, "/pacsim/velocity", on_vel, 10)
log = open(os.path.join(out, "stdout.log"), "w")
procs = [subprocess.Popen(c, stdout=log, stderr=subprocess.STDOUT, start_new_session=True) for c in (mpc_cmd, sim_cmd)]
ok, wall = False, time.time()
while time.time() - wall < 60.0:
    rclpy.spin_once(node, timeout_sec=0.2)
    if state["cut"] is None and state["t0"] is not None and state["t"] - state["t0"] > a.cut:
        state.update(cut=state["t"], v_cut=state["v"])
        print(f"pose cut at {state['v']:.1f} m/s", flush=True)
    if state["cut"] is not None and state["v"] < 0.3:
        print(f"standstill after {state['t'] - state['cut']:.2f} s "
              f"(mean deceleration {state['v_cut'] / (state['t'] - state['cut']):.1f} m/s^2)")
        ok = True
        break
for p in procs:
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=5)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
log.close()
with open(log.name) as f:
    print("".join(line for line in f if "SAFE STOP" in line).strip())
print("PASS" if ok else f"FAIL: still at {state['v']:.1f} m/s, log in {log.name}")
sys.exit(0 if ok else 1)
