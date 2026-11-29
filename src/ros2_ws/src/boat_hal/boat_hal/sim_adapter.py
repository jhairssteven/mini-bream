#!/usr/bin/env python3
"""Publish the high-level boat interface from Gazebo topics.

Planning and controllers always use the field topic names and ``map`` →
``base_link``. This node is the simulation side of that contract: it copies
GPS, IMU, odometry, and LiDAR onto those names, turns normalized thrust
commands into Gazebo newtons. Gazebo keeps its ``blueboat/`` frames on
``/blueboat/tf``; this node is the only publisher of the un-namespaced
``map`` → ``base_link`` tree on ``/tf``.
"""

from __future__ import annotations

import argparse

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from std_msgs.msg import Float32, Float64
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from boat_hal.config import HalConfig

_BEST_EFFORT = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)
# ros_gz_bridge publishes the lidar cloud reliable. A best-effort subscription
# was leaving /rslidar_points silent while Gazebo still produced scans, so the
# Nav2 costmap froze and a moved obstacle never triggered a replan.
_LIDAR = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)
_TF = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=100,
)
_TF_STATIC = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=100,
)


def strip_model_prefix(frame_id: str, prefix: str) -> str:
    """Remove every leading model prefix.

    Gazebo scopes a sensor under the model, then the bridge adds the model
    name again, so a lidar frame arrives as ``blueboat/blueboat/base_link/...``.
    One strip leaves it disconnected from ``base_link``.
    """
    frame = frame_id.lstrip("/")
    if not prefix:
        return frame
    while frame.startswith(prefix):
        frame = frame[len(prefix):]
    return frame


class SimAdapter(Node):
    def __init__(self, config_path: str) -> None:
        super().__init__("sim_adapter")
        hal = HalConfig.from_yaml(config_path)
        backend = hal.backend
        required = ("gps", "imu", "odometry", "left_thrust", "right_thrust", "lidar_points")
        missing = [key for key in required if not backend.get(key)]
        if missing:
            raise RuntimeError(f"sim.yaml backend is missing {missing}")

        self._prefix = str(backend.get("frame_prefix", "blueboat/"))
        model = self._prefix.strip("/")
        self._map_frame = "map"
        self._base_frame = "base_link"
        self._newtons_per_unit = float(hal.newtons_per_unit)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._static_broadcaster = StaticTransformBroadcaster(self)
        tf_in = str(backend.get("tf") or (f"/{model}/tf" if model else "/tf"))
        tf_static_in = str(backend.get("tf_static") or (f"/{model}/tf_static" if model else "/tf_static"))
        # Gazebo pose TF is a high-rate reliable stream, and the lidar cloud is
        # large. Each has its own group so one cannot stall the other; a stalled
        # cloud stops /scan and the costmap keeps the old obstacle.
        sensor_group = MutuallyExclusiveCallbackGroup()
        lidar_group = MutuallyExclusiveCallbackGroup()
        tf_group = MutuallyExclusiveCallbackGroup()

        topics = hal.topics
        self.create_subscription(NavSatFix, backend["gps"], self._on_gps, _BEST_EFFORT, callback_group=sensor_group)
        self.create_subscription(Imu, backend["imu"], self._on_imu, _BEST_EFFORT, callback_group=sensor_group)
        self.create_subscription(Odometry, backend["odometry"], self._on_odom, _BEST_EFFORT, callback_group=sensor_group)
        self.create_subscription(PointCloud2, backend["lidar_points"], self._on_cloud, _LIDAR, callback_group=lidar_group)
        self.create_subscription(Float32, topics.left_thrust, self._on_left, _BEST_EFFORT, callback_group=sensor_group)
        self.create_subscription(Float32, topics.right_thrust, self._on_right, _BEST_EFFORT, callback_group=sensor_group)
        self.create_subscription(TFMessage, tf_in, self._on_tf, _TF, callback_group=tf_group)
        self.create_subscription(TFMessage, tf_static_in, self._on_tf_static, _TF_STATIC, callback_group=tf_group)

        self._gps_pub = self.create_publisher(NavSatFix, topics.gps, _BEST_EFFORT)
        self._imu_pub = self.create_publisher(Imu, topics.imu, _BEST_EFFORT)
        self._odom_pub = self.create_publisher(Odometry, topics.ground_truth_odometry, _BEST_EFFORT)
        self._cloud_pub = self.create_publisher(PointCloud2, topics.lidar_points, _LIDAR)
        self._left_pub = self.create_publisher(Float64, backend["left_thrust"], _BEST_EFFORT)
        self._right_pub = self.create_publisher(Float64, backend["right_thrust"], _BEST_EFFORT)

        self.get_logger().info(
            "sim_adapter: Gazebo topics → "
            f"gps={topics.gps} odom={topics.ground_truth_odometry} "
            f"thrust={topics.left_thrust},{topics.right_thrust} "
            f"({self._newtons_per_unit:.0f} N per unit)"
        )

    def _on_gps(self, msg: NavSatFix) -> None:
        self._gps_pub.publish(msg)

    def _on_imu(self, msg: Imu) -> None:
        msg.header.frame_id = strip_model_prefix(msg.header.frame_id, self._prefix)
        self._imu_pub.publish(msg)

    def _on_odom(self, msg: Odometry) -> None:
        msg.header.frame_id = self._map_frame
        msg.child_frame_id = self._base_frame
        self._odom_pub.publish(msg)
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _on_cloud(self, msg: PointCloud2) -> None:
        msg.header.frame_id = strip_model_prefix(msg.header.frame_id, self._prefix)
        self._cloud_pub.publish(msg)

    def _on_left(self, msg: Float32) -> None:
        self._left_pub.publish(Float64(data=self._to_newtons(msg.data)))

    def _on_right(self, msg: Float32) -> None:
        self._right_pub.publish(Float64(data=self._to_newtons(msg.data)))

    def _to_newtons(self, command: float) -> float:
        clamped = max(-1.0, min(1.0, float(command)))
        return clamped * self._newtons_per_unit

    def _on_tf(self, msg: TFMessage) -> None:
        rewritten = self._rewrite_frames(msg.transforms)
        if rewritten:
            self._tf_broadcaster.sendTransform(rewritten)

    def _on_tf_static(self, msg: TFMessage) -> None:
        rewritten = self._rewrite_frames(msg.transforms)
        if rewritten:
            self._static_broadcaster.sendTransform(rewritten)

    def _rewrite_frames(self, transforms: list) -> list:
        rewritten = []
        for transform in transforms:
            parent = strip_model_prefix(transform.header.frame_id, self._prefix)
            child = strip_model_prefix(transform.child_frame_id, self._prefix)
            prefixed = (
                parent != transform.header.frame_id.lstrip("/")
                or child != transform.child_frame_id.lstrip("/")
            )
            if not prefixed or child == self._base_frame:
                continue
            copy = TransformStamped()
            copy.header.stamp = transform.header.stamp
            copy.header.frame_id = parent
            copy.child_frame_id = child
            copy.transform = transform.transform
            rewritten.append(copy)
        return rewritten


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=None, help="boat_hal sim.yaml path")
    args, _ = parser.parse_known_args()
    from boat_hal.factory import default_config_path

    config_path = args.config or default_config_path("simulation")
    rclpy.init()
    node = SimAdapter(config_path)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
