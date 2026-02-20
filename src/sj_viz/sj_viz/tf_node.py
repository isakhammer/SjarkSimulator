import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import numpy as np


class BoatTfBroadcaster(Node):
    def __init__(self):
        super().__init__("boat_tf_broadcaster")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("convert_legacy_ned_to_enu", False)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.convert_legacy_ned_to_enu = bool(
            self.get_parameter("convert_legacy_ned_to_enu").value
        )
        self._q_enu_from_legacy_ned = np.array(
            [0.0, 1.0 / math.sqrt(2.0), 1.0 / math.sqrt(2.0), 0.0],
            dtype=float,
        )

        self.sub_odom = self.create_subscription(
            Odometry, "/odom", self.odom_cb, 20
        )

        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info("Boat TF broadcaster started (map -> base_link only)")

    @staticmethod
    def quaternion_multiply_wxyz(lhs_wxyz, rhs_wxyz):
        lw, lx, ly, lz = lhs_wxyz
        rw, rx, ry, rz = rhs_wxyz
        return np.array(
            [
                lw * rw - lx * rx - ly * ry - lz * rz,
                lw * rx + lx * rw + ly * rz - lz * ry,
                lw * ry - lx * rz + ly * rw + lz * rx,
                lw * rz + lx * ry - ly * rx + lz * rw,
            ],
            dtype=float,
        )

    @staticmethod
    def normalize_quaternion_wxyz(quaternion_wxyz):
        q = np.asarray(quaternion_wxyz, dtype=float).reshape(4,)
        norm = float(np.linalg.norm(q))
        if norm <= 0.0:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
        return q / norm

    def _legacy_ned_to_enu_vec(self, vec_xyz):
        v = np.asarray(vec_xyz, dtype=float).reshape(3,)
        return np.array([v[1], v[0], -v[2]], dtype=float)

    def _convert_quaternion_legacy_ned_to_enu(self, quat_wxyz):
        q = self.quaternion_multiply_wxyz(self._q_enu_from_legacy_ned, quat_wxyz)
        return self.normalize_quaternion_wxyz(q)

    def odom_cb(self, msg):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.base_frame
        if self.convert_legacy_ned_to_enu:
            pos_enu = self._legacy_ned_to_enu_vec(
                [
                    msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                    msg.pose.pose.position.z,
                ]
            )
            quat_wxyz = np.array(
                [
                    msg.pose.pose.orientation.w,
                    msg.pose.pose.orientation.x,
                    msg.pose.pose.orientation.y,
                    msg.pose.pose.orientation.z,
                ],
                dtype=float,
            )
            quat_enu = self._convert_quaternion_legacy_ned_to_enu(quat_wxyz)
            t.transform.translation.x = float(pos_enu[0])
            t.transform.translation.y = float(pos_enu[1])
            t.transform.translation.z = float(pos_enu[2])
            t.transform.rotation.w = float(quat_enu[0])
            t.transform.rotation.x = float(quat_enu[1])
            t.transform.rotation.y = float(quat_enu[2])
            t.transform.rotation.z = float(quat_enu[3])
        else:
            t.transform.translation.x = msg.pose.pose.position.x
            t.transform.translation.y = msg.pose.pose.position.y
            t.transform.translation.z = msg.pose.pose.position.z
            t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = BoatTfBroadcaster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
