"""Tests for per-motor stick scaling."""

from joystick_control.mix import motor_command


def test_positive_and_negative():
    """Up is positive thrust and down is negative thrust."""
    assert motor_command(1.0, 1.0) == 1.0
    assert motor_command(-1.0, 1.0) == -1.0


def test_scale_limits_one_motor():
    """The gain scales that motor and leaves the sign unchanged."""
    assert motor_command(1.0, 0.5) == 0.5
    assert motor_command(-1.0, 0.4) == -0.4


def test_out_of_range_stick_is_clamped():
    """Stick values outside [-1, 1] do not command more than full thrust."""
    assert motor_command(4.0, 3.0) == 1.0
    assert motor_command(-4.0, 1.0) == -1.0
