"""Tests for the indoor dual-GPS mock."""

import math

import pytest

from frontseat.heading.angles import normalize_angle
from frontseat.heading.mock_gps import (
    baseline_ned_m,
    enu_yaw_to_ned_heading_deg,
    fixed_rtk_flags,
    meters_to_relpos_cm,
    relpos_heading_units,
)
from frontseat.heading.relpos import (
    FLAGS_REL_POS_HEAD_VALID,
    FLAGS_REL_POS_VALID,
    ned_heading_deg_to_enu_yaw_rad,
)


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, math.pi, -math.pi / 2, 2.2])
def test_heading_roundtrip(yaw):
    heading_deg = enu_yaw_to_ned_heading_deg(yaw)
    back = ned_heading_deg_to_enu_yaw_rad(heading_deg)
    assert normalize_angle(back - yaw) == pytest.approx(0.0, abs=1e-6)
    units = relpos_heading_units(yaw)
    from_units = ned_heading_deg_to_enu_yaw_rad(units * 1e-5)
    assert normalize_angle(from_units - yaw) == pytest.approx(0.0, abs=1e-4)


def test_fixed_flags_mark_heading_valid():
    flags = fixed_rtk_flags(moving=True)
    assert flags & FLAGS_REL_POS_HEAD_VALID
    assert flags & FLAGS_REL_POS_VALID


def test_east_heading_baseline_is_east():
    north, east, down = baseline_ned_m(0.0, 1.2827)
    assert north == pytest.approx(0.0, abs=1e-9)
    assert east == pytest.approx(1.2827)
    assert down == 0.0
    assert meters_to_relpos_cm(east) == 128
