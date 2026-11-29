#!/usr/bin/env python3
"""Bridge RViz goals to Nav2 ComputePathToPose and publish /plan for external followers.

A clear plan is held until the goal changes or Nav2 reports the remaining path
in collision. Republishing a new Dubins path every second makes the follower
abandon a turn it has not finished and start the opposite one.
"""

from __future__ import annotations

import math
import sys
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import IsPathValid
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def path_within_horizon(path: Path, robot_xy: tuple[float, float], horizon_m: float) -> Path:
    """Poses from the closest point forward, out to ``horizon_m``.

    Farther poses fall outside the rolling costmap. ``IsPathValid`` treats a
    footprint that leaves the map as lethal, which would force a replan of a
    clear path.
    """
    trimmed = Path()
    trimmed.header = path.header
    poses = path.poses
    if not poses:
        return trimmed
    rx, ry = robot_xy
    start = min(
        range(len(poses)),
        key=lambda i: (poses[i].pose.position.x - rx) ** 2
        + (poses[i].pose.position.y - ry) ** 2,
    )
    trimmed.poses.append(poses[start])
    if horizon_m <= 0.0:
        trimmed.poses.extend(poses[start + 1 :])
        return trimmed
    acc = 0.0
    prev = poses[start].pose.position
    for pose in poses[start + 1 :]:
        point = pose.pose.position
        acc += math.hypot(point.x - prev.x, point.y - prev.y)
        if acc > horizon_m:
            break
        trimmed.poses.append(pose)
        prev = point
    return trimmed


class GoalPathPlanner(Node):
    def __init__(self) -> None:
        super().__init__("goal_path_planner")
        self.declare_parameter("planner_id", "GridBased")
        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("replan_hz", 1.0)
        self.declare_parameter("hold_valid_path", True)
        self.declare_parameter("invalid_cycles_before_replan", 2)
        self.declare_parameter("is_path_valid_service", "/is_path_valid")
        self.declare_parameter("validity_horizon_m", 20.0)
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("robot_base_frame", "base_link")

        self._planner_id = str(self.get_parameter("planner_id").value)
        self._goal_topic = str(self.get_parameter("goal_topic").value)
        self._plan_topic = str(self.get_parameter("plan_topic").value)
        self._replan_hz = float(self.get_parameter("replan_hz").value)
        self._hold_valid_path = bool(self.get_parameter("hold_valid_path").value)
        self._invalid_cycles = max(
            1, int(self.get_parameter("invalid_cycles_before_replan").value)
        )
        self._valid_service = str(self.get_parameter("is_path_valid_service").value)
        self._horizon_m = float(self.get_parameter("validity_horizon_m").value)
        self._global_frame = str(self.get_parameter("global_frame").value)
        self._robot_base_frame = str(self.get_parameter("robot_base_frame").value)
        # /tf is a few hundred Hz. Keeping goal, plan, and validity callbacks on
        # their own group lets them run while the TF listener is busy.
        self._cb = MutuallyExclusiveCallbackGroup()

        qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._plan_pub = self.create_publisher(Path, self._plan_topic, qos)
        self.create_subscription(
            PoseStamped, self._goal_topic, self._goal_cb, 10, callback_group=self._cb
        )

        self._tf_buffer: Optional[Buffer] = None
        self._tf_listener = None
        self._valid_client = None
        if self._hold_valid_path:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._valid_client = self.create_client(
                IsPathValid, self._valid_service, callback_group=self._cb
            )

        self._client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose", callback_group=self._cb
        )
        self._goal: Optional[PoseStamped] = None
        self._busy = False
        self._replan_when_idle = False
        self._held_path: Optional[Path] = None
        self._invalid_streak = 0
        self._validity_pending = False

        if self._replan_hz > 0.0:
            self.create_timer(1.0 / self._replan_hz, self._replan_tick, callback_group=self._cb)

        self.get_logger().info(
            f"Goal path planner: {self._goal_topic} -> {self._plan_topic} "
            f"(planner_id={self._planner_id}, check={self._replan_hz} Hz, "
            f"hold_valid_path={self._hold_valid_path})"
        )

    def _goal_cb(self, msg: PoseStamped) -> None:
        self._goal = msg
        self._invalid_streak = 0
        self.get_logger().info(
            f"New goal ({msg.header.frame_id}): "
            f"({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})"
        )
        self._request_path(force=True)

    def _replan_tick(self) -> None:
        if self._goal is None:
            return
        if not self._hold_valid_path or self._held_path is None:
            self._request_path()
            return
        if self._validity_pending or self._valid_client is None:
            return
        if not self._valid_client.service_is_ready():
            self.get_logger().warning(
                f"{self._valid_service} not available; holding the current plan",
                throttle_duration_sec=5.0,
            )
            return
        robot_xy = self._robot_xy()
        if robot_xy is None:
            self.get_logger().warning(
                f"No TF {self._global_frame} -> {self._robot_base_frame}; holding the current plan",
                throttle_duration_sec=5.0,
            )
            return
        request = IsPathValid.Request()
        request.path = path_within_horizon(self._held_path, robot_xy, self._horizon_m)
        if not request.path.poses:
            return
        self._validity_pending = True
        future = self._valid_client.call_async(request)
        future.add_done_callback(self._validity_cb)

    def _validity_cb(self, future) -> None:
        self._validity_pending = False
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"IsPathValid call failed: {exc}")
            return
        if result is None or result.is_valid:
            self._invalid_streak = 0
            return
        self._invalid_streak += 1
        if self._invalid_streak < self._invalid_cycles:
            self.get_logger().info(
                f"Held plan blocked ({self._invalid_streak}/{self._invalid_cycles})"
            )
            return
        self.get_logger().info("Held plan blocked; replanning")
        self._invalid_streak = 0
        self._request_path()

    def _robot_xy(self) -> Optional[tuple[float, float]]:
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._global_frame,
                self._robot_base_frame,
                rclpy.time.Time(),
            )
        except TransformException:
            return None
        translation = tf.transform.translation
        return (float(translation.x), float(translation.y))

    def _request_path(self, force: bool = False) -> None:
        if self._goal is None:
            return
        if self._busy:
            if force:
                self._replan_when_idle = True
            return
        if not self._client.wait_for_server(timeout_sec=0.0):
            self.get_logger().warning(
                "compute_path_to_pose action server not ready", throttle_duration_sec=5.0
            )
            return

        goal = ComputePathToPose.Goal()
        goal.goal = self._goal
        goal.planner_id = self._planner_id
        goal.use_start = False

        self._busy = True
        self._replan_when_idle = False
        send_future = self._client.send_goal_async(goal)
        send_future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning("ComputePathToPose goal rejected")
            self._busy = False
            self._kick_pending()
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future) -> None:
        self._busy = False
        if self._replan_when_idle:
            self._kick_pending()
            return
        result = future.result().result
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED or result.path.poses is None:
            self.get_logger().warning("Path planning failed")
            self._kick_pending()
            return
        if len(result.path.poses) < 2:
            self.get_logger().warning("Planner returned a path with fewer than 2 poses")
            self._kick_pending()
            return
        self._held_path = result.path
        self._invalid_streak = 0
        self._plan_pub.publish(result.path)
        start = result.path.poses[0].pose.position
        end = result.path.poses[-1].pose.position
        dist = math.hypot(end.x - start.x, end.y - start.y)
        self.get_logger().info(
            f"Published plan with {len(result.path.poses)} poses "
            f"(length ~{dist:.1f} m, frame={result.path.header.frame_id})"
        )
        self._kick_pending()

    def _kick_pending(self) -> None:
        if self._replan_when_idle:
            self._request_path()


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv)
    node = GoalPathPlanner()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
