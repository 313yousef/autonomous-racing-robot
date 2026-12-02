#!/usr/bin/env python3
"""ROS 2 node: LiDAR-only autonomous racing (no SLAM, no Nav2, no map)."""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan

from racing_gap_follower.algorithm import GapFollower, Params, fields


class GapFollowerNode(Node):
    def __init__(self):
        super().__init__("gap_follower")

        # ---- I/O parameters -------------------------------------------
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("output_mode", "twist")      # twist | ackermann
        self.declare_parameter("max_steer", 0.45)           # [rad] ackermann only
        self.declare_parameter("scan_timeout", 0.5)         # [s] watchdog

        # ---- algorithm parameters (defaults come from Params) ---------
        defaults = Params()
        for f in fields(Params):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        params = Params(**{
            f.name: self.get_parameter(f.name).value for f in fields(Params)
        })
        # ints/floats may arrive as the other type from YAML
        params.smooth_window = int(params.smooth_window)

        self.ctrl = GapFollower(params)
        self.mode = self.get_parameter("output_mode").value
        self.max_steer = float(self.get_parameter("max_steer").value)
        self.timeout = float(self.get_parameter("scan_timeout").value)

        if self.mode == "ackermann":
            from ackermann_msgs.msg import AckermannDriveStamped  # lazy import
            self._ack_cls = AckermannDriveStamped
            self.pub = self.create_publisher(
                AckermannDriveStamped, self.get_parameter("cmd_topic").value, 10)
        else:
            self.pub = self.create_publisher(
                Twist, self.get_parameter("cmd_topic").value, 10)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value, self.on_scan, qos)

        self._last_stamp = None
        self._last_rx = self.get_clock().now()
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(
            f"gap_follower ready: mode={self.mode}, v_max={params.v_max} m/s")

    # ------------------------------------------------------------------ #
    def on_scan(self, msg: LaserScan):
        now = self.get_clock().now()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._last_stamp is None or stamp <= self._last_stamp:
            dt = 0.05
        else:
            dt = min(stamp - self._last_stamp, 0.2)
        self._last_stamp = stamp
        self._last_rx = now

        cmd = self.ctrl.step(msg.ranges, msg.angle_min, msg.angle_increment, dt)
        self.publish(cmd.speed, cmd.curvature)

    def watchdog(self):
        age = (self.get_clock().now() - self._last_rx).nanoseconds * 1e-9
        if age > self.timeout:
            self.ctrl.reset()
            self.publish(0.0, 0.0)           # no data -> stop

    def publish(self, speed: float, curvature: float):
        if self.mode == "ackermann":
            m = self._ack_cls()
            m.header.stamp = self.get_clock().now().to_msg()
            m.drive.speed = float(speed)
            steer = math.atan(self.ctrl.p.wheelbase * curvature)
            m.drive.steering_angle = float(
                max(-self.max_steer, min(self.max_steer, steer)))
            self.pub.publish(m)
        else:
            t = Twist()
            t.linear.x = float(speed)
            t.angular.z = float(speed * curvature)   # w = v * kappa
            self.pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = GapFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
