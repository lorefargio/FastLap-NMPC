"""Headless PACSim + one controller (mpc | pid) on the same track, same referee settings.

The MPC can be fed in four ways (chain):
  truth       whole track from file, exact state: isolates the controller
  perception  track from the planner, which sees only PACSim's simulated detections; exact state
  slam        as perception, with pose, speed and cone positions from the EKF SLAM
  graph_slam  the same from a graph SLAM (both SLAMs are private, not part of this repository)

With shadow:=true the chain runs and is recorded, but the MPC drives on the exact data.

With actuators:=true the MPC sends the planned force to the allocator of min_laptime_actuators, and simulated
rear motors and hydraulic brake stand between it and PACSim. actuator_fault: "key=value,..." for that node.

With foxglove:=true the run can be watched live, see run_pipeline.sh in the workspace root.

Used by scripts/run_sim.py. The report is always written to log_dir, so two runs
can never be compared through the same file.
"""

import importlib.util
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
import yaml

sys.path.insert(0, os.path.join(get_package_share_directory("min_laptime_mpc"), "scripts"))
from chains import CHAINS, SLAM, alters_cones, alters_slam, slam_topics  # noqa: E402


def pacsim(name, folder):
    return os.path.join(get_package_share_directory("pacsim"), folder, name)


def pid_node(log_dir):
    """Reuses the PID node, gains included, defined by etdv_pid's own launch file."""
    path = os.path.join(get_package_share_directory("etdv_pid"), "launch", "pid_pacsimlaunch_firstLap.py")
    spec = importlib.util.spec_from_file_location("pid_launch", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    captured = []

    def capture(**kw):
        captured.append(kw)
        return Node(**kw)

    mod.Node = capture
    # The PID node is built inside an OpaqueFunction: evaluate it with our log_dir.
    from launch import LaunchContext
    ctx = LaunchContext()
    ctx.launch_configurations.update(log_dir=log_dir, pid_params="")
    for entity in mod.generate_launch_description().entities:
        if isinstance(entity, OpaqueFunction):
            entity.execute(ctx)
    kw = next(k for k in captured if k["package"] == "etdv_pid")
    return Node(**kw)


def setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    log_dir = get("log_dir")
    sim = Node(
        package="pacsim", namespace="pacsim", executable="pacsim_node", name="pacsim_node", output="screen",
        parameters=[{
            "use_sim_time": True,
            "track_name": get("track"),
            "grip_map_path": pacsim("gripMap.yaml", "tracks"),
            "track_frame": "map",
            "realtime_ratio": 1.0,
            "report_file_dir": log_dir,
            "main_config_path": pacsim("mainConfig.yaml", "config"),
            "perception_config_path": pacsim("perception.yaml", "config"),
            "sensors_config_path": pacsim("sensors.yaml", "config"),
            "vehicle_model_config_path": pacsim("vehicleModel.yaml", "config"),
            "lidar_config_path": pacsim("lidar.yaml", "config"),
            "discipline": "trackdrive",
        }])
    chain = get("chain")
    mpc_sources, planner_sources, extra = {}, {}, []
    if chain != "truth":
        if get("trace_planner") == "true":
            planner_sources["trace_file"] = os.path.join(log_dir, "planner_trace.txt")
        mpc_sources["track_topic"] = "/planner/track"
        fault = get("fault")
        remap, graph_input = [], {}
        moved = alters_slam(fault)
        source = SLAM.get(chain, {"state": "", "cones": ""})
        if fault:
            # Only what the fault alters goes through the injector
            sensors = ("livox_front", "livox_left2", "livox_right2")
            if not moved:
                planner_sources["detection_topics"] = [f"/faulty/{s}/landmarks" for s in sensors]
                remap = [("/pacsim/perception/livox_front/landmarks", "/faulty/livox_front/landmarks")]
                graph_input = {"topic_cones": "/faulty/livox_front/visualization"} if alters_cones(fault) else {}
            extra.append(ExecuteProcess(
                cmd=["python3", os.path.join(get_package_share_directory("min_laptime_mpc"), "scripts", "fault_injector.py"),
                     "--ros-args", "-p", "use_sim_time:=true", "-p", f"fault:={fault}",
                     "-p", f"state_topic:='{source['state']}'", "-p", f"cones_topic:='{source['cones']}'",
                     "-p", f"markers:={str(chain == 'graph_slam').lower()}"], output="screen"))
        if chain in SLAM:
            topics = slam_topics(chain, fault)
            mpc_sources["odometry_topic"] = topics["state"]
            planner_sources.update(pose_source=topics["state"], landmarks_topic=topics["cones"], max_range=float(get("max_range")))
        if chain == "graph_slam":
            params = os.path.join(get_package_share_directory("min_laptime_mpc"), "config", "etdv_slam_pacsim.yaml")
            out = {"topic_pub_pose": source["state"], "topic_pub_cones": source["cones"]}
            extra.append(Node(package="etdv_slam", executable="slam_node", name="slam_node", output="screen",
                              parameters=[params, out, graph_input]))
            # The same point under two names: PACSim's sensors hang from cog
            extra.append(Node(package="tf2_ros", executable="static_transform_publisher", name="cog_static_to_cog",
                              arguments=["--frame-id", "cog_static", "--child-frame-id", "cog"]))
        if chain == "slam":
            ekf = os.path.join(get_package_share_directory("ekf_slam"), "config", "ekf_params.yaml")
            extra.append(Node(package="ekf_slam", executable="ekf_node", name="ekf_node", output="screen",
                              parameters=[ekf, {"use_sim_time": True}], remappings=remap))
        extra.append(Node(package="cone_track_planner", executable="planner_node", name="cone_track_planner", output="screen",
                          parameters=[{"use_sim_time": True}, planner_sources]))
        if get("shadow") == "true":
            mpc_sources = {}
    if get("actuators") == "true":
        act = os.path.join(get_package_share_directory("min_laptime_actuators"), "config", "actuators.yaml")
        with open(get("mpc_params")) as f:
            mpc = yaml.safe_load(f)["mpc_controller"]["ros__parameters"]
        shared = {k: float(mpc[k]) for k in ("wheel_radius", "gear_ratio", "max_torque_per_wheel")}
        fault = {k: yaml.safe_load(v) for k, v in (x.split("=") for x in get("actuator_fault").split(",") if x)}
        extra.append(Node(package="min_laptime_actuators", executable="allocator_node", name="actuator_allocator", output="screen",
                          parameters=[act, shared, {"use_sim_time": True}]))
        extra.append(Node(package="min_laptime_actuators", executable="actuator_sim_node", name="actuator_sim", output="screen",
                          parameters=[act, shared, {"use_sim_time": True, "log_dir": log_dir}, fault]))
        with open(act) as f:
            mpc_sources.update(yaml.safe_load(f)["/**"]["ros__parameters"], actuators=True)
    if get("controller") == "pid":
        ctrl = pid_node(log_dir)
    else:
        ctrl = Node(package="min_laptime_mpc", executable="mpc_pacsim_node", name="mpc_controller", output="screen",
                    parameters=[get("mpc_params"), {"use_sim_time": True, "log_dir": log_dir}, mpc_sources])
    if get("foxglove") == "true":
        extra.append(IncludeLaunchDescription(AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory("foxglove_bridge"), "launch", "foxglove_bridge_launch.xml")),
            # Only what foxglove_layout.json shows, and only to look: the run must not depend on who is watching
            launch_arguments={"address": "127.0.0.1", "port": "8765", "sysinfo": "false", "capabilities": "[connectionGraph,assets]",
                              "topic_whitelist": "['/tf', '/tf_static', '/robot_description', '/clock', '/pose_estimate', '/cones_estimate', "
                                                 "'/ekf/.*', '/planner/.*', '/mpc/.*', '/pacsim/track/visualization', '/pacsim/velocity']"}.items()))
        model = pacsim("separate_model.xacro", "urdf")  # Drawn at the true pose, next to what the SLAM believes
        extra.append(Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
                          parameters=[{"use_sim_time": True, "publish_frequency": 50.0,
                                       "robot_description": Command(["xacro", " ", model])}]))
    stop = RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown(reason="PACSim closed"))]))
    return [sim, stop, ctrl, *extra]


def generate_launch_description():
    params = os.path.join(get_package_share_directory("min_laptime_mpc"), "config", "mpc_params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="mpc", choices=["mpc", "pid"]),
        DeclareLaunchArgument("chain", default_value="truth", choices=CHAINS),
        DeclareLaunchArgument("shadow", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("max_range", default_value="15.0", description="farthest detection the planner uses with a SLAM [m]"),
        DeclareLaunchArgument("fault", default_value="", description="see scripts/fault_injector.py"),
        DeclareLaunchArgument("actuators", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("actuator_fault", default_value=""),
        DeclareLaunchArgument("trace_planner", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("foxglove", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("track"),
        DeclareLaunchArgument("log_dir"),
        DeclareLaunchArgument("mpc_params", default_value=params),
        OpaqueFunction(function=setup),
    ])
