"""Synthetic moving-base RTK samples for indoor stack tests.

The real receivers publish ``/fix/rover``, ``/fix/base``, and ``/navrelposned``.
Indoors NAV-RELPOSNED has ``flags == 0``, so ``rel_pos_heading`` never emits the
heading arrow. These helpers build a fixed-RTK sample the same parser accepts.
"""

from __future__ import annotations

import math

from frontseat.heading.relpos import FLAGS_REL_POS_HEAD_VALID, FLAGS_REL_POS_VALID

# u-blox NAV-RELPOSNED9 flags (HPG 9). carrSoln occupies bits 3-4; 2 = fixed.
FLAG_GNSS_FIX_OK = 1
FLAG_DIFF_SOLN = 2
FLAG_CARR_SOLN_FIXED = 16
FLAG_IS_MOVING = 32

# Antenna separation on the BlueBoat centerline (gps_rover.x - gps_base.x).
DEFAULT_BASELINE_M = 1.2827


def enu_yaw_to_ned_heading_deg(yaw_enu_rad: float) -> float:
    """Inverse of ``ned_heading_deg_to_enu_yaw_rad`` (0 = north, clockwise)."""
    return (90.0 - math.degrees(yaw_enu_rad)) % 360.0


def relpos_heading_units(yaw_enu_rad: float) -> int:
    """u-blox ``rel_pos_heading`` in units of 1e-5 deg."""
    return int(round(enu_yaw_to_ned_heading_deg(yaw_enu_rad) * 1e5)) % 36_000_000


def baseline_ned_m(yaw_enu_rad: float, baseline_m: float) -> tuple[float, float, float]:
    """Rover position relative to the base, in NED meters, along the boat +X axis."""
    north = baseline_m * math.sin(yaw_enu_rad)
    east = baseline_m * math.cos(yaw_enu_rad)
    return north, east, 0.0


def fixed_rtk_flags(moving: bool) -> int:
    """Flag word for a carrier-fixed moving-base solution with a valid heading."""
    flags = (
        FLAG_GNSS_FIX_OK
        | FLAG_DIFF_SOLN
        | FLAGS_REL_POS_VALID
        | FLAG_CARR_SOLN_FIXED
        | FLAGS_REL_POS_HEAD_VALID
    )
    if moving:
        flags |= FLAG_IS_MOVING
    return flags


def meters_to_relpos_cm(meters: float) -> int:
    """Whole centimeters, the integer part of a NAV-RELPOSNED component."""
    return int(round(meters * 100.0))
