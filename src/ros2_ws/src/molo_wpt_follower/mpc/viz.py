"""RViz helpers for molo MPC follower."""

from __future__ import annotations

import math
from typing import Sequence

from geometry_msgs.msg import Point, PoseStamped, Quaternion
from nav_msgs.msg import Path
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Float32, Header
from visualization_msgs.msg import Marker, MarkerArray

from path_reference import PathSample

# Best-effort: a slow RViz or bag subscriber must not block the control loop.
_VIZ_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=10,
)


def _yaw_q(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class MpcVisualizer:
    def __init__(self, node, frame_id: str, topics: dict, viz: dict | None = None):
        self.node = node
        self.frame_id = frame_id
        t = topics
        style = viz or {}
        self.ref_pub = node.create_publisher(Path, t.get("ref_path", "/molo_mpc/ref_path"), _VIZ_QOS)
        self.pred_pub = node.create_publisher(Path, t.get("pred_path", "/molo_mpc/pred_path"), _VIZ_QOS)
        self.pred_vel_pub = node.create_publisher(
            MarkerArray, t.get("pred_velocity", "/molo_mpc/pred_velocity"), _VIZ_QOS
        )
        # Fixed arrow length. Speed is shown by color, not length.
        self._arrow_length_m = float(style.get("pred_arrow_max_m", 0.8))
        self.pose_pub = node.create_publisher(
            PoseStamped, t.get("vehicle_pose", "/molo_mpc/vehicle_pose"), _VIZ_QOS
        )
        self.xte_pub = node.create_publisher(
            Float32, t.get("cross_track_error", "/molo_mpc/cross_track_error"), _VIZ_QOS
        )
        self._traj = Path()
        self._traj.header.frame_id = frame_id
        self.trav_pub = node.create_publisher(
            Path, t.get("traversed_path", "/molo_mpc/traversed_path"), _VIZ_QOS
        )

    def _hdr(self, stamp=None) -> Header:
        h = Header()
        h.stamp = stamp if stamp is not None else self.node.get_clock().now().to_msg()
        h.frame_id = self.frame_id
        return h

    def publish_ref(self, path: Sequence[PathSample], stamp=None) -> None:
        msg = Path()
        msg.header = self._hdr(stamp)
        for p in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = p.x
            ps.pose.position.y = p.y
            ps.pose.orientation = _yaw_q(p.psi)
            msg.poses.append(ps)
        self.ref_pub.publish(msg)

    def publish_pred(self, states) -> None:
        """Publish the predicted polyline, and a fixed-length speed arrow at each pose.

        states rows are (x, y, psi) or (x, y, psi, speed_mps). Arrows are drawn
        only when the speed column is present. The slowest speed on the horizon
        is blue and the fastest is red.
        """
        msg = Path()
        msg.header = self._hdr()
        for row in states:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(row[0])
            ps.pose.position.y = float(row[1])
            ps.pose.orientation = _yaw_q(float(row[2]))
            msg.poses.append(ps)
        self.pred_pub.publish(msg)
        if len(states) and len(states[0]) >= 4:
            self._publish_pred_velocity(states, msg.header)

    def _publish_pred_velocity(self, states, header: Header) -> None:
        speeds = [max(0.0, float(row[3])) for row in states]
        speed_min = min(speeds)
        speed_max = max(speeds)
        span = speed_max - speed_min
        length = max(self._arrow_length_m, 0.05)
        arr = MarkerArray()
        clear = Marker()
        clear.header = header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, row in enumerate(states):
            if span < 1e-4:
                t = 0.5
            else:
                t = (speeds[i] - speed_min) / span
            yaw = float(row[2])
            m = Marker()
            m.header = header
            m.ns = "pred_velocity"
            m.id = i
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            start = Point(x=float(row[0]), y=float(row[1]), z=0.15)
            end = Point(
                x=start.x + length * math.cos(yaw),
                y=start.y + length * math.sin(yaw),
                z=0.15,
            )
            m.points = [start, end]
            m.scale.x = 0.03
            m.scale.y = 0.07
            m.scale.z = 0.08
            # Blue (0, 0, 1) at the slowest speed, red (1, 0, 0) at the fastest.
            m.color.r = float(t)
            m.color.g = 0.0
            m.color.b = 1.0 - float(t)
            m.color.a = 0.95
            arr.markers.append(m)
        self.pred_vel_pub.publish(arr)

    def publish_pose(self, x: float, y: float, psi: float) -> None:
        ps = PoseStamped()
        ps.header = self._hdr()
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation = _yaw_q(psi)
        self.pose_pub.publish(ps)

    def publish_xte(self, xte: float) -> None:
        self.xte_pub.publish(Float32(data=float(xte)))

    def publish_traversed(self, x: float, y: float, psi: float, min_step: float = 0.3) -> None:
        if self._traj.poses:
            last = self._traj.poses[-1].pose.position
            if math.hypot(x - last.x, y - last.y) < min_step:
                return
        ps = PoseStamped()
        ps.header = self._hdr()
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation = _yaw_q(psi)
        self._traj.poses.append(ps)
        out = Path()
        out.header = ps.header
        out.poses = self._traj.poses
        self.trav_pub.publish(out)
