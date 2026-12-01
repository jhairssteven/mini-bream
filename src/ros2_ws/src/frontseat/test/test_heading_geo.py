"""Tests for local ENU conversion."""

import pytest

from frontseat.heading.geo import latlon_to_local_enu, local_enu_to_latlon


def test_origin_is_zero():
    east, north, up = latlon_to_local_enu(40.0, -86.0, 200.0, 40.0, -86.0, 200.0)
    assert east == 0.0
    assert north == 0.0
    assert up == 0.0


def test_north_displacement():
    east, north, _ = latlon_to_local_enu(40.0001, -86.0, 0.0, 40.0, -86.0, 0.0)
    assert east == 0.0
    assert north > 0.0


def test_enu_roundtrip():
    lat, lon, alt = local_enu_to_latlon(12.5, -4.0, 1.5, 40.448417, -86.867750, 180.0)
    east, north, up = latlon_to_local_enu(lat, lon, alt, 40.448417, -86.867750, 180.0)
    assert east == pytest.approx(12.5, abs=1e-3)
    assert north == pytest.approx(-4.0, abs=1e-3)
    assert up == pytest.approx(1.5, abs=1e-6)
