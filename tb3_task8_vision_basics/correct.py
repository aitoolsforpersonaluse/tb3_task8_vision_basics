"""Correct odometry drift using an ArUco marker at a known position."""
import math
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

# Marker face in the world: x, y, and the direction it faces (towards -x)
MX, MY, MYAW = 0.993, 0.0, math.pi


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])


class Correct(Node):
    def __init__(self):
        super().__init__('marker_correction')
        self.odom = None
        self.fix = (0.0, 0.0, 0.0)  # offset from odom to world
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, '/corrected_pose', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PoseStamped, '/aruco/pose', self.on_marker, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.odom = (p.x, p.y, yaw)
        fx, fy, fa = self.fix
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'world'
        out.pose.position.x = fx + math.cos(fa)*p.x - math.sin(fa)*p.y
        out.pose.position.y = fy + math.sin(fa)*p.x + math.cos(fa)*p.y
        out.pose.orientation.z = math.sin((yaw + fa)/2)
        out.pose.orientation.w = math.cos((yaw + fa)/2)
        self.pub.publish(out)

    def on_marker(self, msg):
        if self.odom is None:
            return
        try:
            t = self.buf.lookup_transform('base_footprint', msg.header.frame_id, Time()).transform
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            return
        R = rot(t.rotation)
        p = msg.pose.position
        m = R @ np.array([p.x, p.y, p.z]) + [t.translation.x, t.translation.y, t.translation.z]
        n = R @ rot(msg.pose.orientation)[:, 2]  # marker face direction
        yaw = self.odom[2]  # marker angle is unreliable head-on
        x = MX - (math.cos(yaw)*m[0] - math.sin(yaw)*m[1])
        y = MY - (math.sin(yaw)*m[0] + math.cos(yaw)*m[1])
        ox, oy, oa = self.odom
        a = math.atan2(math.sin(yaw - oa), math.cos(yaw - oa))
        self.fix = (x - (math.cos(a)*ox - math.sin(a)*oy),
                    y - (math.sin(a)*ox + math.cos(a)*oy), a)
        self.get_logger().info(
            f'odom: x={ox:.2f} y={oy:.2f} | marker: x={x:.2f} y={y:.2f} '
            f'yaw={math.degrees(yaw):.0f} deg', throttle_duration_sec=1.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(Correct())
    except KeyboardInterrupt:
        pass
