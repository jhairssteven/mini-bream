#!/usr/bin/env python3
"""Publish mock rover/base fixes and a valid NAV-RELPOSNED for indoor tests.

Run this instead of the two u-blox drivers. ``rel_pos_heading``, ``heading_ekf``,
and ``gps_map_odom`` then drive the rest of the stack without sky view.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from ublox_msgs.msg import NavRELPOSNED9

from frontseat.heading.geo import local_enu_to_latlon
from frontseat.heading.mock_gps import (
    DEFAULT_BASELINE_M,
    baseline_ned_m,
    fixed_rtk_flags,
    meters_to_relpos_cm,
    relpos_heading_units,
)
from frontseat.qos_profiles import reliable_volatile_qos


def lemniscate_xy(t: float, scale_m: float) -> tuple[float, float, float]:
    """Gerono lemniscate. Returns east, north, and ENU yaw of the tangent."""
    a = scale_m
    denom = 1.0 + math.sin(t) ** 2
    east = a * math.cos(t) / denom
    north = a * math.sin(t) * math.cos(t) / denom
    dt = 1e-4
    denom2 = 1.0 + math.sin(t + dt) ** 2
    east2 = a * math.cos(t + dt) / denom2
    north2 = a * math.sin(t + dt) * math.cos(t + dt) / denom2
    yaw = math.atan2(north2 - north, east2 - east)
    return east, north, yaw


class MockDualGpsNode(Node):
    def __init__(self) -> None:
        super().__init__('mock_dual_gps')

        self.declare_parameter('rover_fix_topic', '/fix/rover')
        self.declare_parameter('base_fix_topic', '/fix/base')
        self.declare_parameter('navrelposned_topic', '/navrelposned')
        self.declare_parameter('origin_lat', 40.448417)
        self.declare_parameter('origin_lon', -86.867750)
        self.declare_parameter('origin_alt', 180.0)
        self.declare_parameter('baseline_m', DEFAULT_BASELINE_M)
        self.declare_parameter('rate_hz', 8.0)
        self.declare_parameter('speed_mps', 0.4)
        self.declare_parameter('scale_m', 8.0)
        self.declare_parameter('stationary', False)
        self.declare_parameter('stationary_yaw_deg', 90.0)
        self.declare_parameter('acc_heading_deg', 0.2)

        rover_topic = self.get_parameter('rover_fix_topic').value
        base_topic = self.get_parameter('base_fix_topic').value
        relpos_topic = self.get_parameter('navrelposned_topic').value
        self._origin_lat = float(self.get_parameter('origin_lat').value)
        self._origin_lon = float(self.get_parameter('origin_lon').value)
        self._origin_alt = float(self.get_parameter('origin_alt').value)
        self._baseline_m = float(self.get_parameter('baseline_m').value)
        rate_hz = float(self.get_parameter('rate_hz').value)
        self._dt_s = 1.0 / rate_hz
        self._speed_mps = float(self.get_parameter('speed_mps').value)
        self._scale_m = float(self.get_parameter('scale_m').value)
        self._stationary = bool(self.get_parameter('stationary').value)
        self._stationary_yaw = math.radians(float(self.get_parameter('stationary_yaw_deg').value))
        self._acc_heading = int(round(float(self.get_parameter('acc_heading_deg').value) * 1e5))

        self._t_path = 0.0
        self._rover_pub = self.create_publisher(NavSatFix, rover_topic, reliable_volatile_qos)
        self._base_pub = self.create_publisher(NavSatFix, base_topic, reliable_volatile_qos)
        self._relpos_pub = self.create_publisher(NavRELPOSNED9, relpos_topic, reliable_volatile_qos)
        self.create_timer(self._dt_s, self._tick)

        motion = 'stationary' if self._stationary else f'lemniscate {self._scale_m:.1f} m'
        self.get_logger().info(
            f'mock_dual_gps: {rover_topic} + {base_topic} + {relpos_topic} '
            f'at {rate_hz:.1f} Hz, baseline={self._baseline_m:.3f} m, motion={motion}. '
            f'Replaces the u-blox drivers; do not run both.'
        )

    def _fix(self, stamp, frame_id: str, lat: float, lon: float) -> NavSatFix:
        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.status.status = NavSatStatus.STATUS_GBAS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = self._origin_alt
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        msg.position_covariance[0] = 0.0004
        msg.position_covariance[4] = 0.0004
        msg.position_covariance[8] = 0.0009
        return msg

    def _pose(self) -> tuple[float, float, float]:
        if self._stationary or self._speed_mps <= 0.0:
            return 0.0, 0.0, self._stationary_yaw
        self._t_path += self._dt_s * self._speed_mps / max(self._scale_m, 1.0)
        return lemniscate_xy(self._t_path, self._scale_m)

    def _tick(self) -> None:
        east, north, yaw = self._pose()
        half = 0.5 * self._baseline_m
        bow_east = math.cos(yaw)
        bow_north = math.sin(yaw)
        rover_lat, rover_lon, _ = local_enu_to_latlon(
            east + half * bow_east,
            north + half * bow_north,
            0.0,
            self._origin_lat,
            self._origin_lon,
            self._origin_alt,
        )
        base_lat, base_lon, _ = local_enu_to_latlon(
            east - half * bow_east,
            north - half * bow_north,
            0.0,
            self._origin_lat,
            self._origin_lon,
            self._origin_alt,
        )

        stamp = self.get_clock().now().to_msg()
        self._rover_pub.publish(self._fix(stamp, 'gps_rover', rover_lat, rover_lon))
        self._base_pub.publish(self._fix(stamp, 'gps_base', base_lat, base_lon))

        rel_n, rel_e, rel_d = baseline_ned_m(yaw, self._baseline_m)
        relpos = NavRELPOSNED9()
        relpos.version = 1
        relpos.ref_station_id = 1
        relpos.rel_pos_n = meters_to_relpos_cm(rel_n)
        relpos.rel_pos_e = meters_to_relpos_cm(rel_e)
        relpos.rel_pos_d = meters_to_relpos_cm(rel_d)
        relpos.rel_pos_length = meters_to_relpos_cm(self._baseline_m)
        relpos.rel_pos_heading = relpos_heading_units(yaw)
        relpos.acc_n = 100
        relpos.acc_e = 100
        relpos.acc_d = 200
        relpos.acc_length = 100
        relpos.acc_heading = self._acc_heading
        relpos.flags = fixed_rtk_flags(moving=not self._stationary and self._speed_mps > 0.0)
        self._relpos_pub.publish(relpos)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockDualGpsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
