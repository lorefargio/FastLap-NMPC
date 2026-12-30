#!/usr/bin/env python3
"""
fault_injector.py - stands between PACSim, the SLAM and the MPC, and breaks what goes through.

Started by launch/benchmark.launch.py when a fault is requested (run_sim.py --fault <name>).
Parameter "fault": kind:start:duration:period:value, times in seconds of simulation.
state_topic, cones_topic: output of the SLAM in use. markers: true if that SLAM reads the cones of the
front sensor as markers; they get the same gaps and the same false cones as the detections.

  gap     no detections at all
  ghost   false cones added to every scan (value = mean number per scan), within 12 m
  jump    the map frame moves by value [m]: pose and landmarks together, as when a lap is closed
  slip    only the pose moves by value [m], for the duration: a wrong association, then recovered
  freeze  no more state from the SLAM
  swap    a detection reports the colour of the other side with probability value
  grey    no detection has a colour
"""
import copy
import math
import random

import rclpy
from chains import FAULTY, alters_cones, alters_slam
from nav_msgs.msg import Odometry
from pacsim.msg import Landmark, PerceptionDetections
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

SENSORS = ("livox_front", "livox_left2", "livox_right2")


class FaultInjector(Node):
    def __init__(self):
        super().__init__("fault_injector")
        kind, start, duration, period, value = self.declare_parameter("fault", "none:0:0:0:0").value.split(":")
        self.kind, self.start, self.duration = kind, float(start), float(duration)
        self.period, self.value = float(period), float(value)
        self.random = random.Random(self.declare_parameter("seed", 1).value)
        self.count, self.offset = 0, (0.0, 0.0)
        self.decisions = {}
        state, cones = self.declare_parameter("state_topic", "").value, self.declare_parameter("cones_topic", "").value
        if self.declare_parameter("markers", False).value and alters_cones(kind):
            self.marker_pub = self.create_publisher(MarkerArray, "/faulty/livox_front/visualization", 5)
            self.create_subscription(MarkerArray, "/pacsim/perception/livox_front/visualization", self.on_markers, 5)
        for s in SENSORS if kind in ("gap", "ghost", "swap", "grey") else ():
            pub = self.create_publisher(PerceptionDetections, f"/faulty/{s}/landmarks", 5)
            self.create_subscription(PerceptionDetections, f"/pacsim/perception/{s}/landmarks",
                                     lambda m, s=s, pub=pub: self.on_scan(m, s, pub), 5)
        if not alters_slam(kind) or not state:
            return  # The SLAM output reaches the MPC directly, without this extra hop
        self.odom_pub = self.create_publisher(Odometry, FAULTY["state"], 10)
        self.map_pub = self.create_publisher(MarkerArray, FAULTY["cones"], 5)
        self.create_subscription(Odometry, state, self.on_odometry, 10)
        self.create_subscription(MarkerArray, cones, self.on_map, 5)

    def active(self):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.start
        if t < 0.0:
            return False
        n = int(t // self.period) if self.period > 0.0 else 0
        if n >= self.count:  # A new occurrence
            self.count = n + 1
            angle = self.random.uniform(-math.pi, math.pi)
            step = (self.value * math.cos(angle), self.value * math.sin(angle))
            # Jumps add up, as corrections of the map do
            self.offset = (self.offset[0] + step[0], self.offset[1] + step[1]) if self.kind == "jump" else step
            self.get_logger().info(f"{self.kind} at {t + self.start:.1f} s")
        return t - n * self.period < self.duration

    def decide(self, sensor, stamp):
        """(scan lost, false cone: x, y, class). One decision per scan, whichever of its two messages comes first."""
        key = (sensor, stamp.sec, stamp.nanosec)
        if key not in self.decisions:
            active, ghost = self.active(), None
            if self.kind == "ghost" and active and self.random.random() < self.value:
                r, a = self.random.uniform(2.0, 12.0), self.random.uniform(-1.0, 1.0)
                ghost = (r * math.cos(a), r * math.sin(a), self.random.choice((Landmark.CLASS_BLUE, Landmark.CLASS_YELLOW)))
            self.decisions[key] = (self.kind == "gap" and active, ghost)
            while len(self.decisions) > 50:
                del self.decisions[next(iter(self.decisions))]
        return self.decisions[key]

    def on_scan(self, m, sensor, pub):
        if self.kind in ("swap", "grey"):
            for d in m.detections:
                p = d.class_probabilities
                blue, yellow = p[Landmark.CLASS_BLUE], p[Landmark.CLASS_YELLOW]
                if self.kind == "grey":
                    blue = yellow = 0.0
                elif self.random.random() < self.value:
                    blue, yellow = yellow, blue
                p[Landmark.CLASS_BLUE], p[Landmark.CLASS_YELLOW] = blue, yellow
            pub.publish(m)
            return
        lost, ghost = self.decide(sensor, m.header.stamp)
        if lost:
            return
        if ghost:
            g = Landmark()
            g.header = m.header
            g.pose.pose.position.x, g.pose.pose.position.y = ghost[:2]
            g.class_probabilities[ghost[2]] = 1.0
            g.detection_probability = 1.0
            m.detections.append(g)
        pub.publish(m)

    def on_markers(self, m):
        if not m.markers:
            return
        lost, ghost = self.decide("livox_front", m.markers[0].header.stamp)
        if lost:
            return
        if ghost:
            k = Marker()
            k.header, k.action, k.type = m.markers[0].header, Marker.ADD, Marker.CYLINDER
            k.ns = "blue" if ghost[2] == Landmark.CLASS_BLUE else "yellow"
            k.id = len(m.markers)
            k.pose.position.x, k.pose.position.y, k.pose.position.z = ghost[0], ghost[1], 0.1625  # Half a cone, as PACSim
            k.pose.orientation.w = 1.0
            m.markers.append(k)
        self.marker_pub.publish(m)

    def on_odometry(self, m):
        active = self.active()
        if self.kind == "freeze" and active:
            return
        if self.kind == "jump" or (self.kind == "slip" and active):
            m.pose.pose.position.x += self.offset[0]
            m.pose.pose.position.y += self.offset[1]
        self.odom_pub.publish(m)

    def on_map(self, m):
        if self.kind == "jump":
            m = copy.deepcopy(m)
            for k in m.markers:
                k.pose.position.x += self.offset[0]
                k.pose.position.y += self.offset[1]
        self.map_pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(FaultInjector())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
