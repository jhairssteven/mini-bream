# frontseat

ROS 2 package that runs on the Pi when `src/docker/mini_bream_env.sh start pi` brings up the robot stack. It turns dual-antenna u-blox moving-base RTK into a nav pose, and it forwards autonomy thrust commands to the PWM daemon.

`start pi` starts three containers. Only the `frontseat` container runs this package:

| Container | What it runs |
|-----------|----------------|
| `mini_bream_pwm_daemon` | pigpio PWM daemon (teleop, UDP port 5600) |
| `mini_bream_radio_rx` | SiK / RFD900+ teleop into that daemon |
| `mini_bream_frontseat` | this package, via `src/docker/start_frontseat.sh` |

The frontseat container builds the package, then opens two tmux sessions:

| tmux session | Launch |
|--------------|--------|
| `motor_control` | `ros2 launch frontseat motor_control.launch.py` |
| `rel_pos_heading` | `ros2 launch frontseat rel_pos_heading.launch.py` |

`MOCK_GPS=1` in `src/docker/.env` swaps the u-blox drivers for `mock_dual_gps` in that second session. The default start leaves that unset and talks to the receivers.

## What the Pi launch runs

```
motor_control
    motor_controller          /thrusters/*/thrust_cmd  →  PWM daemon

rel_pos_heading
    ublox_gps_base            /dev/ttyACM0  →  /fix/base
    ublox_gps_rover           /dev/ttyACM1  →  /fix/rover, /navrelposned
    static_tf_broadcaster     config/tf/blueboat_extrinsics.yaml
    rel_pos_heading           center fix + raw / low-pass heading
    heading_ekf               idle while ekf.enabled is false
    gps_map_odom              /odom and map → base_link
```

If either u-blox process exits, `rel_pos_heading.launch.py` shuts the whole launch down. The mock-GPS path does not.

Library code behind the heading nodes is in [`frontseat/heading`](frontseat/heading/README.md). Filter equations and the RViz comparison topics are in [`config/heading/README.md`](config/heading/README.md).

## Motor control

`motor_controller` is the only node in `launch/motor_control.launch.py`. It does not drive GPIO. Every 50 ms it sends a UDP packet to the PWM daemon at `PWM_DAEMON_HOST:PWM_DAEMON_PORT` (`127.0.0.1:5600` in the compose file).

| Input | Type | Role |
|-------|------|------|
| `/thrusters/left/thrust_cmd` | `std_msgs/Float32` | Autonomy port command, clamped to [-1, 1] |
| `/thrusters/right/thrust_cmd` | `std_msgs/Float32` | Autonomy starboard command, clamped to [-1, 1] |
| `/joystick/left_thrust_cmd` | `std_msgs/Float32` | Optional override |
| `/joystick/right_thrust_cmd` | `std_msgs/Float32` | Optional override |
| `/joystick/armed` | `std_msgs/Bool` | Optional override arm |

Commands are best-effort, depth 1. While `/joystick/armed` is true and a joystick message arrived within `joystick_timeout_s` (0.5 s), those commands replace the autonomy pair. On release the node sends one zero packet, then follows `/thrusters/*` again. Radio teleop is applied later, inside the PWM daemon, and wins there while that link is armed. The boat-wide ESC ceiling is also applied in the daemon, not here. On shutdown the node sends a disarmed zero command.

## Moving-base RTK

`launch/rel_pos_heading.launch.py` is the pose stack. Current filter flags are in `config/heading/filtering.yaml`: low-pass on (`alpha: 0.25`) and EKF off, so the low-pass yaw is the heading the rest of the boat uses.

### Receivers

Both configs are applied to receiver RAM on startup and are not saved to flash.

| Node | Config | Device | Publishes |
|------|--------|--------|-----------|
| `ublox_gps_base` | `config/ublox_gps/base.yaml` | `/dev/ttyACM0` | `/fix/base` at 8 Hz |
| `ublox_gps_rover` | `config/ublox_gps/rover.yaml` | `/dev/ttyACM1` | `/fix/rover`, `/navrelposned`, `/navheading` at 8 Hz |

The base is the moving-base primary. Its UART2 sends RTCM to the rover UART1. The rover is the moving-base secondary and is the node that emits `NAV-RELPOSNED`.

### Static frames

`static_tf_broadcaster` publishes every transform in `config/tf/blueboat_extrinsics.yaml`. The pose nodes use these:

| Parent | Child | Use |
|--------|-------|-----|
| `base_link` | `gps_rover` | Bow antenna, +0.64135 m forward |
| `base_link` | `gps_base` | Aft antenna, −0.64135 m forward |
| `base_link` | `gps_center_link` | Midpoint. Heading IMU `frame_id` and averaged fix frame |

`base_link` is deck height, +X bow, +Y port, +Z up. Heading arrows are drawn in `base_link`.

### `rel_pos_heading`

Subscribes to `/navrelposned`, `/fix/rover`, and `/fix/base`.

- Drops `NAV-RELPOSNED` samples whose heading-valid flag is clear, and prints that change on stderr.
- Converts a valid relative heading from u-blox NED azimuth to ENU yaw. Variance comes from `acc_heading`.
- Publishes the raw yaw on `/baseline/heading/raw`, `/baseline/heading/raw/deg`, and `/baseline/heading/marker/raw`.
- With `low_pass.enabled: true`, also publishes the filtered yaw on `/baseline/heading/lfp` and `/baseline/heading/marker/lfp`.
- Averages the two fixes and publishes the center at 8 Hz. The launch remaps `/fix/center` to `/sensors/gps/gps/fix`.

With `ekf.enabled: false` and `low_pass.enabled: true`, this node publishes that low-pass yaw as the nav heading. The launch remaps `/baseline/heading` to `/sensors/imu/imu/data` and `/baseline/heading/deg` to `/heading/deg`. `gps_map_odom` copies that yaw into `/odom`.

With `ekf.enabled: true` this node does not publish the nav heading. That avoids two publishers on the same topic.

### `heading_ekf`

Off in `filtering.yaml` (`ekf.enabled: false`). The node stays in the launch and does not advertise the nav topics. When enabled, it fuses `/baseline/heading/raw` with gyro Z on `/zed/zed/imu/data` and publishes at 50 Hz. The launch remaps its outputs:

| Node topic | Remapped topic | Content |
|------------|----------------|---------|
| `/baseline/heading` | `/sensors/imu/imu/data` | ENU yaw in `gps_center_link`. This is the heading controllers and `gps_map_odom` use |
| `/baseline/heading/deg` | `/heading/deg` | Same yaw in degrees |
| `/baseline/heading/marker/ekf` | (unchanged) | Body-frame arrow in `base_link` |

`use_imu_predict: true`, so a fresh ZED gyro advances yaw between the ~8 Hz GPS updates. Predict stops when the gyro gap exceeds `imu_timeout_s` (0.15 s), when the message dt is outside (0, 1] s, or when the last GPS update is more than 0.2 s old. Gyro Z is clamped to ±3 rad/s. If the GPS innovation exceeds `max_innovation_reset_deg` (20°), the filter snaps back to that GPS yaw. GPS updates still run when the gyro topic is absent.

### `gps_map_odom`

Builds the local pose from the center fix and the nav heading.

| Parameter | Value in the launch |
|-----------|---------------------|
| `gps_topic` | `/sensors/gps/gps/fix` |
| `heading_topic` | `/sensors/imu/imu/data` |
| `odom_topic` | `/odom` |
| `map_frame` / `base_frame` | `map` / `base_link` |
| `publish_tf` | true |
| `flatten_z` | true |
| `min_fix_status` | 0 |
| `recent_path_topic` | `/gps/center/recent_path` (150 points) |

The first accepted fix latches the map origin. Later fixes become local ENU meters (`frontseat.heading.geo`). Z is published as 0. Fixes at (0, 0) are ignored. `/odom` is `map` → `base_link` at 10 Hz, plus an immediate publish on each GPS sample. Twist is a short-window estimate (`velocity_window_s` 0.4 s): linear velocity in the body frame, yaw rate from successive headings unless the IMU message already carries `angular_velocity.z`. `map` → `base_link` and the orange recent-path line go out on a separate timer so a slow TF subscriber cannot stall `/odom`.

## Indoor GPS

Set `MOCK_GPS=1` and restart the frontseat container. `start_frontseat.sh` then launches `rel_pos_heading.launch.py use_mock_gps:=true`. `mock_dual_gps` replaces both u-blox nodes and publishes `/fix/rover`, `/fix/base`, and a carrier-fixed `/navrelposned` at 8 Hz. The rest of the launch is unchanged. Default motion is a figure-eight about 40.448417, −86.867750. Leave `MOCK_GPS` unset on the water.
