"""Serve the virtual joystick page and publish /joystick/* commands."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the virtual joystick on port 8088."""
    return LaunchDescription([
        Node(
            package="joystick_control",
            executable="virtual_joystick",
            name="virtual_joystick",
            output="screen",
            parameters=[{
                "host": "0.0.0.0",
                "port": 8088,
                "max_thrust": 1.0,
                "command_timeout_s": 0.8,
                "publish_hz": 20.0,
            }],
        ),
    ])
