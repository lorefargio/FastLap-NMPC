"""The SLAMs a run can use and the topics each one speaks on. Only place where they are written:
read by launch/benchmark.launch.py and run_sim.py; fault_injector.py gets them as parameters."""

SLAM = {
    # state: nav_msgs/Odometry, pose in map and twist in the car frame; cones: MarkerArray in a stable order
    # latency: std_msgs/Float64, time spent on a scan [ms]
    "slam": {"state": "/ekf/odometry", "cones": "/ekf/map_cones", "process": "ekf_node", "latency": "/ekf/latency_ms"},
    "graph_slam": {"state": "/pose_estimate", "cones": "/cones_estimate", "process": "slam_node"},
}
CHAINS = ["truth", "perception", *SLAM]
FAULTY = {"state": "/faulty/odometry", "cones": "/faulty/map_cones"}


def alters_slam(fault):
    """True if the fault acts on what the SLAM gives, false if on what it receives. fault: kind:start:..."""
    return fault.split(":")[0] in ("jump", "slip", "freeze")


def alters_cones(fault):
    """True if the fault adds or removes detections: the graph SLAM must miss the same ones."""
    return fault.split(":")[0] in ("gap", "ghost")


def slam_topics(chain, fault=""):
    """Topics planner and MPC listen to."""
    return FAULTY if alters_slam(fault) else SLAM[chain]
