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

try:
    from molo_msgs.msg import ControllerTelemetry
except ImportError:  # pragma: no cover - workspace may not have molo_msgs built yet
    ControllerTelemetry = None  # type: ignore

# Best-effort: a slow RViz or bag subscriber must not block the control loop.
_VIZ_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=10,
)


def _view_text(
    header: Header,
    ns: str,
    marker_id: int,
    text: str,
    x: float,
    y: float,
    z: float,
    r: float,
    g: float,
    b: float,
) -> Marker:
    m = Marker()
    m.header = header
    m.ns = ns
    m.id = marker_id
    m.type = Marker.TEXT_VIEW_FACING
    m.action = Marker.ADD
    m.pose.position.x = float(x)
    m.pose.position.y = float(y)
    m.pose.position.z = float(z)
    m.pose.orientation.w = 1.0
    m.scale.z = 0.28
    m.color.r = r
    m.color.g = g
    m.color.b = b
    m.color.a = 1.0
    m.text = text
    return m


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
        self.ilos_pub = node.create_publisher(
            MarkerArray, t.get("ilos_heading", "/molo_mpc/ilos_heading"), _VIZ_QOS
        )
        # Fixed arrow length. Speed is shown by color, not length.
        self._arrow_length_m = float(style.get("pred_arrow_max_m", 0.8))
        # Fixed length of the ILOS target-heading arrow.
        self._ilos_arrow_m = float(style.get("ilos_arrow_m", 2.5))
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
        self._telem_pub = None
        if ControllerTelemetry is not None:
            self._telem_pub = node.create_publisher(
                ControllerTelemetry,
                t.get("telemetry", "/molo_mpc/telemetry"),
                _VIZ_QOS,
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

    def publish_ilos(
        self,
        x: float,
        y: float,
        psi_d: float,
        lookahead: tuple[float, float] | None = None,
    ) -> None:
        """Arrow along the ILOS target heading, and the lookahead point on the path.

        The arrow is the heading sent to the yaw loop. It includes the integral
        correction, so it does not always point at the lookahead marker.
        """
        header = self._hdr()
        length = max(self._ilos_arrow_m, 0.3)
        arr = MarkerArray()
        clear = Marker()
        clear.header = header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        heading = Marker()
        heading.header = header
        heading.ns = "ilos_heading"
        heading.id = 0
        heading.type = Marker.ARROW
        heading.action = Marker.ADD
        heading.pose.orientation.w = 1.0
        start = Point(x=float(x), y=float(y), z=0.35)
        end = Point(
            x=start.x + length * math.cos(psi_d),
            y=start.y + length * math.sin(psi_d),
            z=0.35,
        )
        heading.points = [start, end]
        heading.scale.x = 0.06
        heading.scale.y = 0.16
        heading.scale.z = 0.2
        heading.color.r = 1.0
        heading.color.g = 0.78
        heading.color.b = 0.05
        heading.color.a = 0.95
        arr.markers.append(heading)
        # Sit the caption just beside the arrow tip so it does not cover the head.
        side_x = -math.sin(psi_d)
        side_y = math.cos(psi_d)
        arr.markers.append(
            _view_text(
                header,
                "ilos_heading_label",
                3,
                "target heading",
                end.x + 0.35 * side_x,
                end.y + 0.35 * side_y,
                0.7,
                1.0,
                0.78,
                0.05,
            )
        )

        if lookahead is not None:
            lx, ly = lookahead
            carrot = Marker()
            carrot.header = header
            carrot.ns = "ilos_lookahead"
            carrot.id = 1
            carrot.type = Marker.SPHERE
            carrot.action = Marker.ADD
            carrot.pose.position.x = float(lx)
            carrot.pose.position.y = float(ly)
            carrot.pose.position.z = 0.35
            carrot.pose.orientation.w = 1.0
            carrot.scale.x = 0.35
            carrot.scale.y = 0.35
            carrot.scale.z = 0.35
            carrot.color.r = 1.0
            carrot.color.g = 0.55
            carrot.color.b = 0.0
            carrot.color.a = 0.95
            arr.markers.append(carrot)

            link = Marker()
            link.header = header
            link.ns = "ilos_lookahead"
            link.id = 2
            link.type = Marker.LINE_STRIP
            link.action = Marker.ADD
            link.pose.orientation.w = 1.0
            link.points = [Point(x=float(x), y=float(y), z=0.2), Point(x=float(lx), y=float(ly), z=0.2)]
            link.scale.x = 0.04
            link.color.r = 1.0
            link.color.g = 0.55
            link.color.b = 0.0
            link.color.a = 0.7
            arr.markers.append(link)
            to_x, to_y = float(lx) - float(x), float(ly) - float(y)
            span = math.hypot(to_x, to_y)
            if span < 1e-6:
                off_x, off_y = 0.35, 0.0
            else:
                off_x, off_y = -0.35 * to_y / span, 0.35 * to_x / span
            arr.markers.append(
                _view_text(
                    header,
                    "ilos_lookahead_label",
                    4,
                    "lookahead",
                    float(lx) + off_x,
                    float(ly) + off_y,
                    0.7,
                    1.0,
                    0.55,
                    0.0,
                )
            )

        self.ilos_pub.publish(arr)

    def publish_pose(self, x: float, y: float, psi: float) -> None:
        ps = PoseStamped()
        ps.header = self._hdr()
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation = _yaw_q(psi)
        self.pose_pub.publish(ps)

    def publish_xte(self, xte: float) -> None:
        self.xte_pub.publish(Float32(data=float(xte)))

    def publish_telemetry(
        self,
        *,
        t: float,
        x: float,
        y: float,
        psi: float,
        u: float = float("nan"),
        v: float = float("nan"),
        r: float = float("nan"),
        xte: float = float("nan"),
        u_cmd: float = float("nan"),
        r_ref: float = float("nan"),
        v_ref: float = float("nan"),
        kappa: float = float("nan"),
        approach: str = "",
        thrust_l_n: float = float("nan"),
        thrust_r_n: float = float("nan"),
        u_g: float = float("nan"),
        u_mpc: float = float("nan"),
        psi_d: float = float("nan"),
        x_force: float = float("nan"),
        n_moment: float = float("nan"),
        u_mpc_ref: float = float("nan"),
        v_mpc_ref: float = float("nan"),
        r_mpc_ref: float = float("nan"),
    ) -> None:
        """BEST_EFFORT live sample for ground-station plots (no-op if molo_msgs missing)."""
        if self._telem_pub is None or ControllerTelemetry is None:
            return
        msg = ControllerTelemetry()
        msg.header = self._hdr()
        msg.t = float(t)
        msg.x = float(x)
        msg.y = float(y)
        msg.psi = float(psi)
        msg.u = float(u)
        msg.v = float(v)
        msg.r = float(r)
        msg.xte = float(xte)
        msg.u_cmd = float(u_cmd)
        msg.r_ref = float(r_ref)
        msg.v_ref = float(v_ref)
        msg.kappa = float(kappa)
        msg.approach = str(approach or "")
        msg.thrust_l_n = float(thrust_l_n)
        msg.thrust_r_n = float(thrust_r_n)
        msg.u_g = float(u_g)
        msg.u_mpc = float(u_mpc)
        msg.psi_d = float(psi_d)
        msg.x_force = float(x_force)
        msg.n_moment = float(n_moment)
        msg.u_mpc_ref = float(u_mpc_ref)
        msg.v_mpc_ref = float(v_mpc_ref)
        msg.r_mpc_ref = float(r_mpc_ref)
        self._telem_pub.publish(msg)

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
