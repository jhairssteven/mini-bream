"""Web-page joystick that can override autonomy thrust commands.

Open ``http://<this-host>:<port>/`` from a computer or phone on the boat
WiFi. Arm on the page to take the motors. Disarm, close the page, or lose
the link and the node publishes zero thrust with armed false so
``motor_controller`` hands the motors back to ``/thrusters/*/thrust_cmd``.

While armed, a centered stick keeps publishing zero and still overrides
autonomy, so the boat stays stopped until Disarm. The physical radio link
still wins inside ``pwm_daemon`` when that link is armed.
"""

from __future__ import annotations

import socket
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from joystick_control.mix import motor_command
from joystick_control.qos_profiles import best_effort_volatile_qos
from joystick_control.web_server import TeleopWebServer


def load_page() -> str:
    """Return the joystick HTML shipped with this package."""
    page = Path(__file__).resolve().parent / "web" / "index.html"
    return page.read_text(encoding="utf-8")


def _lan_ip() -> str:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("192.168.0.1", 9))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


class VirtualJoystick(Node):
    """Publish joystick thrust from the browser WebSocket."""

    def __init__(self) -> None:
        """Start the web server and the thrust publishers."""
        super().__init__("virtual_joystick")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8088)
        self.declare_parameter("max_thrust", 1.0)
        self.declare_parameter("command_timeout_s", 0.8)
        self.declare_parameter("publish_hz", 20.0)

        host = self.get_parameter("host").value
        port = int(self.get_parameter("port").value)
        self._max_thrust = max(0.0, min(1.0, float(self.get_parameter("max_thrust").value)))
        self._timeout_s = float(self.get_parameter("command_timeout_s").value)
        publish_hz = float(self.get_parameter("publish_hz").value)
        if publish_hz <= 0.0:
            raise ValueError("publish_hz must be positive")

        self._server = TeleopWebServer(str(host), port, load_page(), self._max_thrust)
        self._server.start()
        self._was_armed = False

        self._left_pub = self.create_publisher(
            Float32, "/joystick/left_thrust_cmd", best_effort_volatile_qos
        )
        self._right_pub = self.create_publisher(
            Float32, "/joystick/right_thrust_cmd", best_effort_volatile_qos
        )
        self._armed_pub = self.create_publisher(
            Bool, "/joystick/armed", best_effort_volatile_qos
        )
        self.create_timer(1.0 / publish_hz, self._publish)
        self.get_logger().info(
            f"Virtual joystick at http://{_lan_ip()}:{self._server.port}/ "
            f"(max_thrust={self._max_thrust:.2f})"
        )

    def _command(self) -> tuple[float, float, bool]:
        state = self._server.snapshot()
        now = time.monotonic()
        fresh = state.last_rx > 0.0 and (now - state.last_rx) <= self._timeout_s
        if state.armed and not fresh:
            self._server.disarm()
            return 0.0, 0.0, False
        if not state.armed or not fresh:
            return 0.0, 0.0, False
        gain = self._max_thrust * state.scale
        left = motor_command(state.left, gain)
        right = motor_command(state.right, gain)
        return left, right, True

    def _publish(self) -> None:
        left, right, armed = self._command()
        if armed != self._was_armed:
            if armed:
                self.get_logger().warn("Joystick armed: overriding autonomy")
            else:
                self.get_logger().warn("Joystick disarmed: publishing zero, autonomy may resume")
            self._was_armed = armed
        self._publish_state(left, right, armed)

    def _publish_state(self, left: float, right: float, armed: bool) -> None:
        # Zeros go out before the armed flag drops, so a mux that still sees
        # armed=true for one cycle applies zero rather than the last stick value.
        self._left_pub.publish(Float32(data=float(left)))
        self._right_pub.publish(Float32(data=float(right)))
        self._armed_pub.publish(Bool(data=armed))

    def destroy_node(self):
        """Release the motors, then stop the web server."""
        self._server.disarm()
        try:
            self._publish_state(0.0, 0.0, False)
        except Exception:  # noqa: BLE001
            pass
        self._server.close()
        return super().destroy_node()


def main(args=None) -> None:
    """Run the virtual joystick node."""
    rclpy.init(args=args)
    node = VirtualJoystick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
