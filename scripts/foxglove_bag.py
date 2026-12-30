#!/usr/bin/env python3
"""
foxglove_bag.py - turns the raw bag of a run (run_sim.py --bag) into one light .db3 to open in Foxglove

Usage (container): foxglove_bag.py <raw bag folder> <file.db3> [--grey]

Messages get the time of the simulation instead of that of their arrival: the replay is smooth also where the
recording lagged. --grey, for runs without colours: the SLAM still labels its cones by colour, which the planner does
not read, and here they become grey. High rates are thinned, and the car is embedded: a file cannot load the meshes of the URDF.
"""
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import rosbag2_py
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import ColorRGBA
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

# Topic: shortest time between two messages [s]
KEPT = {"/cones_estimate": 0.1, "/ekf/map_cones": 0.1, "/planner/cones": 0.0, "/planner/visualization": 0.0, "/mpc/predicted_path": 0.02,
        "/mpc/predicted_spheres": 0.02, "/pacsim/velocity": 0.02, "/pacsim/track/visualization": 1e9}
RECORDED = ["/tf", *KEPT]
TF_PERIOD = 0.01
DETAIL = 0.02  # Of the model of the car [m]


def car_marker():
    """The visual meshes of PACSim's URDF as triangles in the car frame, wheels straight."""
    folder = os.path.join(get_package_share_directory("pacsim"), "urdf")
    files = {f.lower(): os.path.join(folder, f) for f in os.listdir(folder)}
    robot = ET.parse(os.path.join(folder, "separate_model.xacro")).getroot()
    numbers = lambda e, key: np.array([float(v) for v in e.get(key).split()])
    parent = {j.find("child").get("link"): (j.find("parent").get("link"), numbers(j.find("origin"), "xyz"))
              for j in robot.findall("joint")}  # All joints have zero rpy
    m = Marker()
    m.header.frame_id, m.ns, m.type, m.frame_locked = "car", "car", Marker.TRIANGLE_LIST, True
    m.scale.x = m.scale.y = m.scale.z = m.color.a = m.pose.orientation.w = 1.0
    for link in robot.findall("link"):
        mesh = link.find("visual/geometry/mesh")
        if mesh is None or link.get("name") not in parent:
            continue
        with open(files[os.path.basename(mesh.get("filename")).lower()], "rb") as f:
            data = f.read()
        count = int.from_bytes(data[80:84], "little")
        facets = np.frombuffer(data, np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attribute", "<u2")]), count, 84)
        yaw, offset, name = numbers(link.find("visual/origin"), "rpy")[2], np.zeros(3), link.get("name")
        points = facets["v"].reshape(-1, 3) * numbers(mesh, "scale")
        # Details below DETAIL disappear: 250000 triangles would slow Foxglove down
        corners, index = np.unique(np.round(points / DETAIL).astype(int), axis=0, return_inverse=True)
        index = index.reshape(-1, 3)
        index = index[(index[:, 0] != index[:, 1]) & (index[:, 1] != index[:, 2]) & (index[:, 0] != index[:, 2])]
        _, kept = np.unique(np.sort(index, axis=1), axis=0, return_index=True)
        points = corners[index[kept]].reshape(-1, 3) * DETAIL
        points = points @ np.array([[np.cos(yaw), np.sin(yaw), 0], [-np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        while name in parent:
            name, xyz = parent[name]
            offset = offset + xyz
        dark = "side" in link.get("name") or "wheel" in link.get("name")
        shade = ColorRGBA(r=0.12, g=0.12, b=0.13, a=1.0) if dark else ColorRGBA(r=0.85, g=0.87, b=0.9, a=1.0)
        m.points += [Point(x=x, y=y, z=z) for x, y, z in (points + offset).tolist()]
        m.colors += [shade] * len(points)
    return m


def grey(data):
    m = deserialize_message(data, MarkerArray)
    for k in m.markers:
        k.color.r = k.color.g = k.color.b = 0.75
        for c in k.colors:
            c.r = c.g = c.b = 0.75
    return serialize_message(m)


def main():
    raw, target = sys.argv[1:3]
    to_grey = ("/cones_estimate", "/ekf/map_cones") if "--grey" in sys.argv else ()
    formats = rosbag2_py.ConverterOptions("cdr", "cdr")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=raw, storage_id="sqlite3"), formats)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    work = tempfile.mkdtemp()
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=os.path.join(work, "bag"), storage_id="sqlite3"), formats)
    for name, kind in {**{t: k for t, k in types.items() if t in RECORDED}, "/car": "visualization_msgs/msg/Marker"}.items():
        writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format="cdr"))

    now, last, count, waiting = None, {}, {}, []

    def write(topic, data, period=0.0):
        if topic in last and now - last[topic] < period * 1e9 - 1000:
            return
        last[topic] = now
        count[topic] = count.get(topic, 0) + 1
        writer.write(topic, data, now)

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == "/tf":
            pose = [t for t in deserialize_message(data, TFMessage).transforms if t.header.frame_id == "map" and t.child_frame_id == "car"]
            if not pose:
                continue
            stamp = pose[-1].header.stamp.sec * 10**9 + pose[-1].header.stamp.nanosec
            first, now = now is None, stamp if now is None else max(now, stamp)
            if first:
                write("/car", serialize_message(car_marker()))
                for t, d in waiting:  # Sent before the car was anywhere
                    write(t, d)
            write("/tf", serialize_message(TFMessage(transforms=pose[-1:])), TF_PERIOD)
        elif topic in KEPT:
            if topic in to_grey:
                data = grey(data)
            if now is None:
                waiting.append((topic, data))
            else:
                write(topic, data, KEPT[topic])
    del writer  # Closes the file
    if now is None:
        sys.exit("no pose of the car in the bag")
    db3 = [f for f in os.listdir(os.path.join(work, "bag")) if f.endswith(".db3")]
    assert len(db3) == 1, db3
    os.makedirs(os.path.dirname(os.path.abspath(target)), exist_ok=True)
    shutil.copy(os.path.join(work, "bag", db3[0]), target)
    shutil.rmtree(work)
    print(f"{target}: {os.path.getsize(target) / 1e6:.0f} MB, {now / 1e9:.1f} s of simulation")
    for t in sorted(count):
        print(f"  {t:30s}{count[t]:6d} messages")
    for t in RECORDED:
        if t not in count and not t.startswith("/ekf"):
            print(f"  MISSING {t}")


if __name__ == "__main__":
    main()
