#!/usr/bin/env python3
"""
opw_tr_sampler_node.py

Opening-Window Time-Ratio (OPW-TR) odometry sampler for the recovery layer.

This node is the OPW-TR counterpart of dream_sampler_node.py: it records a
landmark when the maximum synchronized Euclidean distance between the opening
window's anchor--current segment and the intermediate odometry points exceeds
`eps` (Meratnia & de By 2004). It drives the same RecordLandmark service, so
it can be swapped in place of dream_sampler_node without changing the rest of
the stack.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from recovery_interfaces.srv import RecordLandmark

import dream_core


class OpwTrSamplerNode(Node):
    """OPW-TR landmark sampler (thin ROS 2 wrapper)."""

    def __init__(self):
        super().__init__("opw_tr_sampler_node")

        self.odom_topic = self.declare_parameter("odom_topic", "/odom").value
        self.service_name = self.declare_parameter("service_name", "record_landmark").value
        self.eps = self.declare_parameter("eps", 0.05).value

        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10)
        self.record_cli = self.create_client(RecordLandmark, self.service_name)

        self._buf = []  # (t, x, y) since the last anchor
        self._anchor = None
        self._n_events = 0
        self._last_event_stamp = None
        self._unwrapped_psi = 0.0
        self._have_psi = False

        self.get_logger().info(
            f"OpwTrSamplerNode ready. odom='{self.odom_topic}' "
            f"service='{self.service_name}' eps={self.eps}")

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if not all(math.isfinite(v) for v in (x, y)):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        q = msg.pose.pose.orientation
        psi = dream_core.quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if not self._have_psi:
            self._unwrapped_psi = psi
            self._have_psi = True
        else:
            self._unwrapped_psi = dream_core.unwrap_delta(self._unwrapped_psi, psi)

        if self._anchor is None:
            self._anchor = (stamp, x, y)
            self._buf = [(stamp, x, y)]
            self._last_event_stamp = stamp
            self._n_events += 1
            self._record_landmark(1.0)
            return

        self._buf.append((stamp, x, y))
        trigger = False
        at, ax, ay = self._anchor
        bt, bx, by = stamp, x, y
        dt_span = bt - at
        if dt_span > 1e-9 and len(self._buf) >= 3:
            worst = 0.0
            for (pt, px, py) in self._buf[1:-1]:
                f = (pt - at) / dt_span
                xh = ax + f * (bx - ax)
                yh = ay + f * (by - ay)
                d = math.hypot(px - xh, py - yh)
                worst = max(worst, d)
            trigger = worst > self.eps

        if trigger:
            dt = stamp - self._last_event_stamp if self._last_event_stamp is not None else 1.0
            frequency = 1.0 / dt if dt > 1e-3 else 1.0
            self._last_event_stamp = stamp
            self._n_events += 1
            # reset anchor to the previous sample (the deviation point)
            prev = self._buf[-2]
            self._anchor = (prev[0], prev[1], prev[2])
            self._buf = [prev]
            self._record_landmark(frequency)

    def _record_landmark(self, frequency):
        if not self.record_cli.service_is_ready():
            self.get_logger().warn(
                f"Service '{self.service_name}' not ready; skipping landmark.",
                throttle_duration_sec=5.0)
            return
        request = RecordLandmark.Request()
        request.theta = self._unwrapped_psi
        request.frequency = frequency
        future = self.record_cli.call_async(request)


def main(args=None):
    rclpy.init(args=args)
    node = OpwTrSamplerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
