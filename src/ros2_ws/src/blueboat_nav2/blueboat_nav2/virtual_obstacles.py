#!/usr/bin/env python3
"""Publish RViz-clicked circles as a costmap point cloud.

The real lidar still owns /scan. This cloud is a second obstacle-layer source
that only marks, so field obstacles and virtual ones can be used together.
"""

from __future__ import annotations

import math
import struct
import sys

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener


def circle_points(
    cx: float,
    cy: float,
    z: float,
    radius: float,
    spacing: float,
) -> list[tuple[float, float, float]]:
    """Points that fill a disk. Spacing should be at or under the costmap cell size."""
    step = spacing if spacing > 0.0 else max(radius, 1e-3)
    n = int(math.ceil(radius / step)) if radius > 0.0 else 0
    limit = radius * radius + 1e-9
    points: list[tuple[float, float, float]] = []
    for ix in range(-n, n + 1):
        for iy in range(-n, n + 1):
            dx = ix * step
            dy = iy * step
            if dx * dx + dy * dy <= limit:
                points.append((cx + dx, cy + dy, z))
    if not points:
        points.append((cx, cy, z))
    return points


def _rotate(qx: float, qy: float, qz: float, qw: float, x: float, y: float, z: float):
    # q * v * q^-1, with v as a pure quaternion.
    ix = qw * x + qy * z - qz * y
    iy = qw * y + qz * x - qx * z
    iz = qw * z + qx * y - qy * x
    iw = -qx * x - qy * y - qz * z
    return (
        ix * qw + iw * -qx + iy * -qz - iz * -qy,
        iy * qw + iw * -qy + iz * -qx - ix * -qz,
        iz * qw + iw * -qz + ix * -qy - iy * -qx,
    )


def xyz_cloud(frame_id: str, stamp, points: list[tuple[float, float, float]]) -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(points)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = True
    msg.data = b"".join(struct.pack("<fff", x, y, z) for x, y, z in points)
    return msg


class VirtualObstacles(Node):
    def __init__(self) -> None:
        super().__init__("virtual_obstacles")
        self.declare_parameter("clicked_topic", "/clicked_point")
        self.declare_parameter("cloud_topic", "/virtual_obstacles")
        self.declare_parameter("clear_topic", "/virtual_obstacles/clear")
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("radius_m", 0.5)
        self.declare_parameter("point_spacing_m", 0.15)
        self.declare_parameter("point_z_m", 1.0)
        self.declare_parameter("publish_hz", 2.0)

        self._clicked_topic = str(self.get_parameter("clicked_topic").value)
        self._cloud_topic = str(self.get_parameter("cloud_topic").value)
        self._clear_topic = str(self.get_parameter("clear_topic").value)
        self._frame = str(self.get_parameter("global_frame").value)
        self._radius = float(self.get_parameter("radius_m").value)
        self._spacing = float(self.get_parameter("point_spacing_m").value)
        self._z = float(self.get_parameter("point_z_m").value)
        publish_hz = float(self.get_parameter("publish_hz").value)

        self._centers: list[tuple[float, float]] = []
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pub = self.create_publisher(PointCloud2, self._cloud_topic, qos_profile_sensor_data)
        # RViz Publish Point publishes best effort, matching this sensor QoS.
        self.create_subscription(
            PointStamped, self._clicked_topic, self._clicked_cb, qos_profile_sensor_data
        )
        self.create_subscription(Empty, self._clear_topic, self._clear_cb, 10)
        if publish_hz > 0.0:
            self.create_timer(1.0 / publish_hz, self._publish)

        self.get_logger().info(
            f"Virtual obstacles: {self._clicked_topic} -> {self._cloud_topic} "
            f"(radius={self._radius:.2f} m, clear={self._clear_topic})"
        )

    def _clicked_cb(self, msg: PointStamped) -> None:
        xy = self._to_map(msg)
        if xy is None:
            return
        self._centers.append(xy)
        self.get_logger().info(
            f"Virtual obstacle {len(self._centers)} at ({xy[0]:.2f}, {xy[1]:.2f}), "
            f"radius {self._radius:.2f} m"
        )
        self._publish()

    def _clear_cb(self, _msg: Empty) -> None:
        count = len(self._centers)
        self._centers.clear()
        self.get_logger().info(f"Cleared {count} virtual obstacle(s)")
        self._publish()

    def _to_map(self, msg: PointStamped) -> tuple[float, float] | None:
        frame = str(msg.header.frame_id).strip().lstrip("/")
        target = self._frame.strip().lstrip("/")
        x = float(msg.point.x)
        y = float(msg.point.y)
        z = float(msg.point.z)
        if not frame or frame == target:
            return (x, y)
        try:
            tf = self._tf_buffer.lookup_transform(self._frame, msg.header.frame_id, rclpy.time.Time())
        except TransformException as exc:
            self.get_logger().warning(
                f"No TF {self._frame} <- {msg.header.frame_id}: {exc}"
            )
            return None
        rotation = tf.transform.rotation
        translation = tf.transform.translation
        rx, ry, _rz = _rotate(rotation.x, rotation.y, rotation.z, rotation.w, x, y, z)
        return (rx + translation.x, ry + translation.y)

    def _publish(self) -> None:
        points: list[tuple[float, float, float]] = []
        for cx, cy in self._centers:
            points.extend(circle_points(cx, cy, self._z, self._radius, self._spacing))
        self._pub.publish(xyz_cloud(self._frame, self.get_clock().now().to_msg(), points))


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv)
    node = VirtualObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
