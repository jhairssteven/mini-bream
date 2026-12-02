# heading

Python helpers for the moving-base RTK pose that `rel_pos_heading.launch.py` runs on the Pi. The ROS nodes live one level up (`RelPosHeadingNode`, `HeadingEkfNode`, `GpsMapOdomNode`, `MockDualGpsNode`). This package parses u-blox relative heading, filters yaw, and builds the messages those nodes publish.

How the nodes are wired, and which heading is definitive, is in the [frontseat README](../../README.md). Filter math and the comparison topics are in [config/heading/README.md](../../config/heading/README.md). Current numbers are in `config/heading/filtering.yaml` (`low_pass.enabled: true`, `ekf.enabled: false`). The low-pass yaw is the nav heading.

## Layout

| File | Used by | Role |
|------|---------|------|
| `relpos.py` | `rel_pos_heading` | `NAV-RELPOSNED9` → ENU yaw, variance, validity flags |
| `angles.py` | filters, EKF node, `gps_map_odom` | Wrap to [-π, π]; yaw from a quaternion |
| `filters/low_pass.py` | `rel_pos_heading` | Wrapped exponential low-pass (`alpha` 0.25) |
| `filters/ekf.py` | `heading_ekf` | 1-D yaw EKF: gyro predict, GPS update |
| `filter_config.py` | both heading nodes | Declares and reads the `low_pass` / `ekf` parameter tree |
| `ros_msgs.py` | `rel_pos_heading`, `heading_ekf` | `sensor_msgs/Imu`, heading arrow, averaged `NavSatFix` |
| `geo.py` | `gps_map_odom`, `mock_dual_gps` | Local ENU ↔ WGS84 about a latched origin |
| `mock_gps.py` | `mock_dual_gps` | Synthetic fixed-RTK baseline and flag word |

## `relpos.py`

`parse_nav_relposned9` reads one `ublox_msgs/NavRELPOSNED9`:

- `rel_pos_heading` is 1e-5 degrees, NED azimuth (0 = north, clockwise). `ned_heading_deg_to_enu_yaw_rad` turns that into ROS yaw about +Z, counterclockwise from east.
- `acc_heading` is 1-sigma in the same 1e-5 degree units. The measurement variance is that sigma in radians, squared, and at least 1e-6 rad².
- Heading is valid when flag bit `0x100` is set (`FLAGS_REL_POS_HEAD_VALID`). `rel_pos_heading` ignores the sample otherwise. Position-valid (`0x4`) is parsed and not used by the node.

## Filters

`load_heading_filter_config` declares the shared parameter tree, then the launch file overlays `filtering.yaml`.

`LowPassHeadingFilter.update` seeds on the first sample, then steps by `alpha` along the wrapped error. `rel_pos_heading` runs it on every valid GPS yaw and publishes the result on the `/baseline/heading/lfp` topics. With the EKF disabled, that same yaw is also the nav heading on `/sensors/imu/imu/data`.

`HeadingEkf` keeps yaw and a variance:

- `update` initializes from the first GPS yaw. Later updates scale the reported variance by `gps_variance_scale` (0.02), apply the wrapped Kalman update, and cap the posterior variance at that scaled measurement variance.
- `predict` integrates gyro Z and grows variance by `process_noise_var * dt`, capped at `max_variance_rad2` (0.005).
- `HeadingEkfNode` calls `reset` before an update whose innovation exceeds 20°, so the next `update` re-initializes from GPS.

`heading_ekf` reads yaw back out of the raw IMU with `yaw_from_quaternion` (covariance index 8 is the yaw variance; a non-positive value is replaced with 0.1 rad²).

## Messages

`build_imu_msg` writes yaw into `orientation` and puts the variance at `orientation_covariance[8]`. Roll and pitch variances are −1 (unknown). `gps_map_odom` treats a negative yaw variance as “no heading”.

`build_center_fix` is the arithmetic mean of the rover and base latitude, longitude, altitude, and position covariance. The launch publishes it as `/sensors/gps/gps/fix` in frame `gps_center_link`.

`build_heading_marker` draws an RViz arrow. The Pi nodes call it with `body_aligned=True` and a yaw of 0 for the raw arrow (along +X / bow), or the wrapped filter-minus-raw angle for the low-pass and EKF arrows. Raw, low-pass, and EKF arrows are offset in Y so they can be compared in `base_link`.

## Local coordinates

`latlon_to_local_enu` is a WGS84 tangent-plane conversion (semi-major axis 6378137 m): east from Δlon, north from Δlat, up from Δalt. `gps_map_odom` latches the origin on the first fix that is not (0°, 0°) and whose `status` is at least `min_fix_status`, then stores east/north. The launch flattens Z, so `/odom` and `map` → `base_link` use up = 0.

`local_enu_to_latlon` is the inverse. `mock_dual_gps` uses it to place the two antennas half a baseline either side of a figure-eight (or a fixed yaw). `mock_gps.baseline_ned_m` and `fixed_rtk_flags` fill the `NAV-RELPOSNED` the real rover would have sent, including the heading-valid and carrier-fixed bits, so `parse_nav_relposned9` accepts it. The antenna separation constant is 1.2827 m, the `gps_rover` / `gps_base` extrinsics.
