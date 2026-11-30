"""Per-motor stick scaling."""

from __future__ import annotations


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def motor_command(stick: float, scale: float) -> float:
    """Scale one motor stick into a thrust command in [-1, 1].

    Positive ``stick`` is positive thrust. ``scale`` is a gain in [0, 1].
    """
    gain = _clamp(scale, 0.0, 1.0)
    return _clamp(stick, -1.0, 1.0) * gain
