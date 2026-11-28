# Docker architecture

This document covers the production, teleoperation, ground-station, and Jetson perception images.

```mermaid
flowchart LR
    subgraph GS["Ground-station computer (.103)"]
        Xbox["Xbox controller<br/>/dev/input/js0"]
        Telemetry["telemetry_tx<br/>mini-bream:telemetry"]
        GRadio["SiK / RFD900+ radio<br/>serial USB"]
        Rviz["ground_station<br/>mini-bream:ground-station<br/>RViz2"]

        Xbox --> Telemetry
        Telemetry --> GRadio
        Rviz -.->|"ROS 2 DDS"| Pi
        Rviz -.->|"ROS 2 DDS"| Jetson
    end

    GRadio <-->|"9-byte serial commands<br/>over telemetry radio"| RRadio

    subgraph Pi["Raspberry Pi (.100)"]
        RRadio["SiK / RFD900+ radio<br/>serial USB"]
        RadioRx["radio_rx<br/>mini-bream:teleop"]
        Pwm["pwm_daemon<br/>mini-bream:teleop"]
        Frontseat["frontseat<br/>mini-bream:frontseat<br/>motors + RTK"]
        Motors["ESCs / motors"]

        RRadio --> RadioRx
        RadioRx -->|"UDP radio command"| Pwm
        Frontseat -->|"UDP ROS command"| Pwm
        Pwm -->|"pigpio hardware PWM"| Motors
    end


    subgraph Jetson["Jetson Orin Nano (.102)"]
        Perception["perception<br/>mini-bream:perception"]
        Airy["RS-LiDAR-AIRY"]
        Zed["ZED 2i"]

        Airy --> Perception
        Zed --> Perception
    end
```

## Images and services

- `Dockerfile.ground_station.telemetry_tx` builds `mini-bream:telemetry` (joystick → SiK/RFD900+ radio, no ROS).
- `Dockerfile.ground_station` builds `mini-bream:ground-station` (RViz2 topic viewer).
- `Dockerfile.teleop` builds `mini-bream:teleop` (`radio_rx`, `pwm_daemon` on the Pi).
- `Dockerfile.frontseat` builds `mini-bream:frontseat` (Pi: motor control + RTK).
- `Dockerfile.perception` builds `mini-bream:perception` (Jetson: RoboSense Airy + ZED 2i).
- `Dockerfile.autonomy` builds `mini-bream:autonomy` (Jetson/dev: H0 MPC, ILOS+PID, planning experiments).
- `Dockerfile.simulation` builds `mini-bream:simulation` (BlueBoat Gazebo HAL).

## Compose files

| Compose file | Host | Services |
|--------------|------|----------|
| `docker-compose.ground.telemetry.yaml` | Ground PC | `telemetry_tx` (emergency teleop radio) |
| `docker-compose.ground.yml` | Ground PC (`.103`) | `ground_station` (RViz2) |
| `docker-compose.frontseat.yml` | Pi / Jetson | Pi: `pwm_daemon`, `radio_rx`, `frontseat` · Jetson: `perception` |
| `docker-compose.autonomy.yml` | Jetson / dev PC | `autonomy` (H0 + ILOS experiments) |
| `docker-compose.simulation.yml` | Dev PC | `simulation` (BlueBoat Gazebo) |

All stacks mount the host `/etc/localtime` and pass `TZ` so container clocks match the host
(ROS images default to UTC; without this, logs and LiDAR stamps can look like epoch/1970).
`mini_bream_env.sh` auto-exports `TZ` from the host; set `TZ` in `.env` for manual compose.

**Host wall clock** still matters: Pi GPS/odom and Jetson LiDAR stamp with each host’s time.
chrony keeps the three clocks together. The ground station serves NTP; the Jetson
follows it and keeps serving if the ground station leaves Wi-Fi range, and the Pi
follows the Jetson over Ethernet. Before field stacks:

```bash
cd src/docker
./sync_field_time.sh
./sync_field_time.sh --check
```

`start pi|jetson|autonomy` runs `preflight_host_clock.sh` and aborts if the host
looks like Unix epoch / before 2024. Override with `SKIP_CLOCK_PREFLIGHT=1` only if
intentional.

## Motor command priority

`pwm_daemon` chooses one source:

1. Fresh, armed radio command
2. Fresh ROS command
3. Neutral motor output if neither source is valid

## Start commands

Copy `src/docker/.env.example` to `src/docker/.env` and uncomment overrides for your dev laptop. Production hosts leave `.env` absent or fully commented.

```bash
cp src/docker/.env.example src/docker/.env   # once, on dev machine
```

Use the role launcher (recommended):

```bash
cd src/docker
chmod +x mini_bream_env.sh

./mini_bream_env.sh start pi       # pwm_daemon + radio_rx + frontseat
./mini_bream_env.sh start jetson   # LiDAR network + perception
./mini_bream_env.sh start gs       # telemetry_tx + RViz ground_station
./mini_bream_env.sh start autonomy # H0 + ILOS experiment runner (Jetson or dev)
./mini_bream_env.sh start sim      # BlueBoat Gazebo simulation

./mini_bream_env.sh stop pi        # remove Pi containers (compose down -v)
./mini_bream_env.sh stop jetson    # remove perception
./mini_bream_env.sh stop gs        # remove ground_station + telemetry_tx
./mini_bream_env.sh stop autonomy  # remove autonomy container
./mini_bream_env.sh stop sim       # remove simulation container
```

### Autonomy experiments (H0 + ILOS)

All planning/control experiments run in `mini_bream_autonomy`. Python deps (dubins, osqp, scipy, scikit-optimize) are baked into the image at build time — no `pip install` during field tests.

**Simulation (dev laptop):**

```bash
cd src/docker
./mini_bream_env.sh start sim              # terminal 1: Gazebo
./mini_bream_env.sh start autonomy --build # terminal 2: Nav2 + ILOS/H0

# Inside autonomy container:
docker exec -it mini_bream_autonomy bash
source /opt/ros/humble/setup.bash && source /workspace/ros2_ws/install/setup.bash
ros2 launch mission_planner molo_autonomy.launch.py platform:=blueboat_sim controller:=ilos

# RViz: 2D Goal Pose sends goals; Nav2 plans to /plan, ILOS follows
rviz2 -d /workspace/docker/config/molo_autonomy.rviz --ros-args -p use_sim_time:=true
```

**Field (real boat):**

```bash
./mini_bream_env.sh start autonomy --build
ros2 launch mission_planner molo_autonomy.launch.py platform:=blueboat controller:=ilos use_sim_time:=false
```

Standalone H0 / ILOS controllers (no Nav2), from inside `mini_bream_autonomy`:

```bash
cd /workspace/ros2_ws/src/molo_wpt_follower/h0_boat
./run_real_boat.sh --platform sim
./run_real_boat.sh --platform real

cd /workspace/ros2_ws/src/molo_wpt_follower/ilos_boat
./run_real_boat.sh --platform sim
./run_real_boat.sh --platform real
```

Each launcher waits for GPS/IMU on the ROS graph (and `motor_controller` on real).

Controllers publish thrust directly to `/thrusters/*/thrust_cmd` over DDS; `motor_controller` on the Pi forwards to `pwm_daemon`.

DDS overrides for autonomy live in `src/docker/.env` (see `.env.example`). Production Jetson uses `cyclonedds.jetson.xml` by default; laptop conected to robot LAN `AUTONOMY_CYCLONEDDS_URI=file:///etc/cyclonedds.xml` or `AUTONOMY_CYCLONEDDS_URI=` for local sim.


Verify DDS from autonomy (should list Pi GPS + Jetson perception topics):

```bash
docker exec mini_bream_autonomy bash -lc \
  'source /opt/ros/humble/setup.bash && ros2 topic list | grep -E fix|sensors|thrusters|rslidar'
```

GPS topics use reliable QoS; if `ros2 topic echo` shows no data, add `--qos-reliability reliable`.

Smoke-test the pipeline:

```bash
cd src/docker
./test_autonomy_pipeline.sh
```

Start options: `--build`, `--dry-run` (Pi PWM safe mode), `--no-telemetry` (GS RViz only), `--detach-frontseat`.

Sync code to Jetson or ground station from the Pi:

```bash
chmod +x mini_bream_sync.sh
./mini_bream_sync.sh jetson --restart --build
./mini_bream_sync.sh gs --restart
```

Uses `rsync` over SSH. Set `SSHPASS_JETSON` / `SSHPASS_GROUND` for password auth, or use SSH keys.

Manual compose commands:

```bash
docker compose -f docker-compose.ground.telemetry.yaml up --build
```

Ground station RViz2 (same LAN as robot, `192.168.0.103`):

```bash
xhost +local:docker
docker compose -f docker-compose.ground.yml up --build
```

Pi (motors + RTK):

```bash
docker compose -f docker-compose.frontseat.yml up -d --build pwm_daemon radio_rx
docker compose -f docker-compose.frontseat.yml up --build frontseat
```

Jetson (LiDAR + ZED 2i):

```bash
# Secondary IP for factory LiDAR destination (see rslidar_airy README)
sudo LIDAR_IFACE=eth0 \
  ../ros2_ws/src/frontseat/config/rslidar_airy/setup_network.sh

# ZED calibration file must exist in config/zed2i/settings/ (see zed2i README)
docker compose -f docker-compose.frontseat.yml up --build perception
```

If Jetson `docker compose build` fails with DNS errors (`iptables: false` daemon), build with:

```bash
docker build --network=host -f Dockerfile.perception -t mini-bream:perception ../
```

The `perception` service sets `build.network: host` for the same reason.

See `../ros2_ws/src/frontseat/config/rslidar_airy/README.md` and `../teleop/README.md`.

## Cross-host ROS (Pi ↔ Jetson ↔ ground station)

All ROS hosts use `network_mode: host`, so Docker is not isolating ROS traffic. Topics are discovered via DDS on the LAN.

Requirements:

1. **Same RMW** — `frontseat`, `perception`, and `ground_station` use `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. Fast DDS and Cyclone cannot talk to each other.
2. **Same domain** — set the same `ROS_DOMAIN_ID` on all hosts (default `0`).
3. **Static peers** — `cyclonedds.xml` (Pi), `cyclonedds.jetson.xml` (Jetson perception + autonomy, pin `192.168.0.102`), `cyclonedds.ground.xml` (ground station, Wi-Fi). Mount the correct file per host.

Verify from autonomy (Jetson):

```bash
docker exec mini_bream_autonomy bash -lc \
  'source /opt/ros/humble/setup.bash && ros2 topic list | grep -E fix|sensors|thrusters|rslidar'
```

Verify from ground station:

```bash
docker exec mini_bream_ground_station bash -lc \
  'source /opt/ros/humble/setup.bash && ros2 topic list | grep -E zed|rslidar|fix|thrusters'
```

Verify from Pi:

```bash
docker exec mini_bream_frontseat bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/ros2_ws/install/setup.bash && ros2 topic list | grep -E zed|rslidar'
```

Peer list in `src/docker/cyclonedds.xml`:

```xml
<Peer address="192.168.0.100"/>  <!-- Pi -->
<Peer address="192.168.0.102"/>  <!-- Jetson -->
<Peer address="192.168.0.103"/>  <!-- Ground station (RViz) -->
```

Set `CYCLONEDDS_URI=file:///etc/cyclonedds.xml` in each compose service.

## Static TF (`base_link` frame tree)

Sensor mount transforms live in `../ros2_ws/src/frontseat/config/tf/blueboat_extrinsics.yaml` and are published by `static_tf_broadcaster` on **Jetson perception** only. The ZED wrapper publishes the internal camera chain (`zed_camera_link` → optical frames) with `publish_tf:=true`; only the boat mount `base_link` → `zed_camera_link` is in the YAML. Ground station RViz uses fixed frame `base_link` and receives the tree over DDS.

BlueBoat hull mesh (ArduPilot SITL model) is in `frontseat/meshes/blueboat/` and rendered via `robot_description.launch.py` + RViz `RobotModel` display.

## Bandwidth report

After changing router or Wi‑Fi setup, measure sensor load vs link capacity:

```bash
cd src/docker
chmod +x bandwidth_report.sh

# From Pi (SSH keys to Jetson + ground). Optional passwords via env:
# export SSHPASS_JETSON=... SSHPASS_GROUND=...
./bandwidth_report.sh | tee reports/bandwidth_$(date +%Y%m%d_%H%M%S).txt
```

Override hosts/paths if needed:

```bash
PI_IP=192.168.0.101 GROUND_IP=192.168.0.103 ROUTER_MODEL="MyNewRouter" \
  GROUND_REPO="/path/to/mini-bream/src/docker" \
  ./bandwidth_report.sh
```

Requires: `perception` on Jetson, `frontseat` on Pi (optional), `mini-bream:ground-station` image on ground, `iperf3` for link test. Takes ~3–5 minutes.

## ROS 2 workspace build and rosbag recording

All runtime images (`frontseat`, `perception`, `ground_station`) install shared deps via
`install_ros2_ws_deps.sh` (colcon, ublox apt packages, rosbag2 + mcap, LiDAR build libs).

**Do not colcon-build the `ublox` git submodule** — use apt `ros-humble-ublox-msgs` /
`ros-humble-ublox-gps` instead (avoids missing `asio` when building from source).

Build the mounted workspace inside any container:

```bash
docker exec -it mini_bream_frontseat bash -lc '/workspace/docker/build_ros2_workspace.sh'
# or on Jetson:
docker exec -it mini_bream_perception bash -lc '/workspace/docker/build_ros2_workspace.sh'
```

Record bags (persisted on the host under `src/field_tests/rosbags/`):

```bash
docker exec -it mini_bream_frontseat bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/ros2_ws/install/setup.bash && \
   ros2 launch frontseat rosbag.launch.py bag_storage:=mcap bag_suffix:=rtk_test'
```

Launch args: `record_bag`, `bag_suffix`, `bag_storage` (`mcap` default, or `sqlite3`), `record_perception` (`true` default; set `false` to skip LiDAR/ZED). Bags are written to
`/workspace/field_tests/rosbags/YYYY-MM-DD/rosbag_YYYY-MM-DD_HH-MM-SS[_suffix]/`.

On Humble, `ros2 bag record` defaults to sqlite3 — pass **`-s mcap`** for MCAP. On Jetson, ZED topics are `/zed/zed/rgb/color/rect/image`, etc. The launch file sources
`/opt/zed_ws` so `zed_msgs` types resolve. Manual recording:

```bash
docker exec -it mini_bream_perception record_rosbag bag_suffix:=zed_test
# or
docker exec -it mini_bream_autonomy bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/ros2_ws/install/setup.bash && \
   ros2 bag record -s mcap -a -o /workspace/field_tests/rosbags/$(date +%F)/manual_all'
```
