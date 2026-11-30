#! /usr/bin/python3
"""ROS bridge: /thrusters/*/thrust_cmd → PWM daemon (does NOT touch GPIO).

Commands in [-1, 1] are passed through. Boat-wide ESC ceiling is applied once
in pwm_daemon (device profile max_thrust).

A fresh armed /joystick/* command overrides autonomy. On release the bridge
sends one zero command, then follows /thrusters/*/thrust_cmd again. Radio
teleop still wins inside pwm_daemon when that link is armed.
"""

import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from frontseat.qos_profiles import best_effort_volatile_qos

# Mounted at /opt/teleop in the prod container
sys.path.insert(0, os.environ.get("TELEOP_PATH", "/opt/teleop"))
from ipc import PwmDaemonClient  # noqa: E402
from protocol import SOURCE_ROS  # noqa: E402


class MotorControllerNode(Node):
    def __init__(self, node_name: str = "motor_controller"):
        super().__init__(node_name)
        self.left_thrust = 0.0
        self.right_thrust = 0.0
        self.seq = 0
        self._joy_left = 0.0
        self._joy_right = 0.0
        self._joy_armed = False
        self._joy_rx = 0.0
        self._thrust_source = "autonomy"
        self._zero_before_handoff = False
        self.declare_parameter("joystick_timeout_s", 0.5)

        host = os.environ.get("PWM_DAEMON_HOST", "127.0.0.1")
        port = int(os.environ.get("PWM_DAEMON_PORT", "5600"))
        self.client = PwmDaemonClient(host=host, port=port)
        self.get_logger().info(f"PWM daemon at udp://{host}:{port} (pass-through ±1)")

        self.create_subscription(
            Float32, "/thrusters/right/thrust_cmd", self.__right_thrust_cbk, best_effort_volatile_qos
        )
        self.create_subscription(
            Float32, "/thrusters/left/thrust_cmd", self.__left_thrust_cbk, best_effort_volatile_qos
        )
        self.create_subscription(
            Float32, "/joystick/right_thrust_cmd", self.__joy_right_cbk, best_effort_volatile_qos
        )
        self.create_subscription(
            Float32, "/joystick/left_thrust_cmd", self.__joy_left_cbk, best_effort_volatile_qos
        )
        self.create_subscription(
            Bool, "/joystick/armed", self.__joy_armed_cbk, best_effort_volatile_qos
        )
        # Keep daemon fed even if only one side updates
        self.create_timer(0.05, self.__publish_to_daemon)

    def __left_thrust_cbk(self, msg: Float32):
        self.left_thrust = max(-1.0, min(1.0, float(msg.data)))

    def __right_thrust_cbk(self, msg: Float32):
        self.right_thrust = max(-1.0, min(1.0, float(msg.data)))

    def __touch_joystick(self) -> None:
        self._joy_rx = time.monotonic()

    def __joy_left_cbk(self, msg: Float32):
        self._joy_left = max(-1.0, min(1.0, float(msg.data)))
        self.__touch_joystick()

    def __joy_right_cbk(self, msg: Float32):
        self._joy_right = max(-1.0, min(1.0, float(msg.data)))
        self.__touch_joystick()

    def __joy_armed_cbk(self, msg: Bool):
        self._joy_armed = bool(msg.data)
        self.__touch_joystick()

    def __publish_to_daemon(self):
        timeout_s = float(self.get_parameter("joystick_timeout_s").value)
        joy_fresh = self._joy_rx > 0.0 and (time.monotonic() - self._joy_rx) <= timeout_s
        if self._joy_armed and joy_fresh:
            left = self._joy_left
            right = self._joy_right
            source = "joystick"
        else:
            left = self.left_thrust
            right = self.right_thrust
            source = "autonomy"
        if self._thrust_source == "joystick" and source == "autonomy":
            self.get_logger().info("Joystick released: zero thrust, then autonomy")
            self._zero_before_handoff = True
        elif source != self._thrust_source:
            self.get_logger().info("Thrust source → joystick")
        self._thrust_source = source
        if self._zero_before_handoff:
            left = 0.0
            right = 0.0
            self._zero_before_handoff = False
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.client.send(
            source=SOURCE_ROS,
            left=left,
            right=right,
            arm=True,
            seq=self.seq,
        )

    def destroy_node(self):
        try:
            self.client.send(SOURCE_ROS, 0.0, 0.0, arm=False)
            self.client.close()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
