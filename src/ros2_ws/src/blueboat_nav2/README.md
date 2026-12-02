# blueboat_nav2

Nav2-based local planning for BlueBoat: LiDAR → costmap → Smac hybrid (Dubins) planner → `/plan`.

Low-level control is **not** handled by Nav2. The ILOS, H0, or GS-MPC follower in `molo_wpt_follower` subscribes to `/plan`.

## Stack

```
/rslidar_points
  → pointcloud_to_laserscan → /scan_raw
  → scan_stamp_sync → /scan   # align scan time with odom/TF (field LiDAR stamp lag)
  → Nav2 global costmap (rolling, 60×60 m @ 0.25 m)
  → SmacPlannerHybrid (Dubins, footprint 1.20×0.93 m)
  → goal_path_planner (RViz /goal_pose → ComputePathToPose)
  → /plan
  → ILOS / H0 / GS-MPC follower
```

## Launch

```bash
# Planning only
ros2 launch blueboat_nav2 nav2_planning.launch.py platform:=blueboat_sim

# Full autonomy (TF bridge + Nav2 + follower)
ros2 launch mission_planner molo_autonomy.launch.py platform:=blueboat_sim controller:=ilos
ros2 launch mission_planner molo_autonomy.launch.py platform:=blueboat_sim controller:=gs
```

| Platform | `platform` arg | Base link frame | Odom |
|----------|----------------|-----------------|------|
| Simulation | `blueboat_sim` | `blueboat/base_link` | Gazebo GT odom |
| Real boat | `blueboat` | `blueboat/blueboat/base_link` | `/odom` (`gps_map_odom`) |

## Goals

In RViz, use **2D Goal Pose** (publishes `/goal_pose`). The planner keeps that `/plan` and asks Nav2 `is_path_valid` at 1 Hz. A new plan is published only when the goal changes, or when the boat's footprint along the remaining path is in collision for two checks in a row.

`planner_server` has no parameter for that. It plans only when asked. Nav2's usual place for the decision is a behavior tree in `bt_navigator`. The Humble navigate-to-pose tree replans on a 1 Hz `RateController` with no validity check, which is what made the boat drop a turn and start the opposite one. A tree that keeps the path until it is blocked looks like:

```xml
<RateController hz="1.0">
  <Fallback>
    <IsPathValid path="{path}"/>
    <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
  </Fallback>
</RateController>
```

That tree comes with `bt_navigator` and a Nav2 controller. This stack does not run those; the follower is ILOS, H0, or GS-MPC. `goal_path_planner` is the same check without the navigator.

## `goal_path_planner`

The node does not search the costmap. `planner_server` owns the costmap and Smac. This node only decides **when** to ask for a path, then publishes that path for the follower.

```
/goal_pose ──► goal_path_planner ──action──► planner_server (Smac)
                     │                            │
                     │◄── /is_path_valid ─────────┘
                     │
                     └── /plan ──► ILOS / H0 / GS-MPC
```

It keeps two pieces of state: the latest goal, and the last path it published (`held path`). `/plan` is latched (`transient_local`), and it is published only when that held path is replaced. The follower treats every new `/plan` as a new reference, so republishing a slightly different Dubins curve every second makes it abandon the turn it is in.

A 1 Hz timer does not replan by itself. Each tick:

1. If there is a goal and no held path, call `ComputePathToPose` (`use_start` false, so Smac starts from the live boat pose).
2. Otherwise take `map` → `base_link` from TF, keep the poses from the closest point out to `validity_horizon_m`, and call `/is_path_valid`. That service checks the hull footprint on the costmap. Poses past the horizon are left out: they fall outside the rolling window, and this Nav2 version reports a footprint off the map as a collision.
3. A clear answer resets a counter. A blocked answer increments it. After `invalid_cycles_before_replan` blocked answers in a row (2 by default), the node asks Smac again and publishes the new path. One noisy return does not flip the path.
4. If TF or `/is_path_valid` is down, the held path stays. A failed plan does not clear it either.

A new `/goal_pose` always plans immediately, even if the previous path was clear. While a plan request is in flight, a newer goal is queued and planned when the current request finishes; the stale result is dropped.

`/tf` arrives at a few hundred hertz. Goal, timer, action, and service callbacks sit on their own callback group, with a two-thread executor, so that stream does not delay a plan result.

## Virtual obstacles

RViz **Publish Point** (`/clicked_point`, Fixed Frame `map`) drops a filled circle onto the costmap. The default radius is `radius_m` (0.5 m). The node republishes `/virtual_obstacles` (PointCloud2, frame `map`) at 2 Hz. The obstacle layer lists that topic as a second source that marks and does not clear, so `/scan` from the real lidar is unchanged. `expected_update_rate: 0` on that source means planning continues when nothing is publishing.

Publish `std_msgs/Empty` on `/virtual_obstacles/clear` to drop every circle. The next lidar sweep then erases the cells. A circle only forces a new plan once it lies inside `validity_horizon_m` of the boat.

## Parameters

- `config/nav2_blueboat_sim.yaml` — simulation
- `config/nav2_blueboat_real.yaml` — field / real boat

Footprint is the Blue Robotics deployed hull (1.20 m × 0.93 m). `inflation_radius` is
≥ the circumscribed radius (~0.76 m) so soft costs cover the full footprint during Smac
search; hard collisions still use the polygon. `minimum_turning_radius` is 5.7 m, the
same Dubins radius the ILOS/GS follower uses. A tighter arc demands yaw rate `v/R`,
which this boat does not produce once speed is above about 0.4 m/s; the resulting
cross-track error used to make the next plan hook the opposite direction.

### `/scan observation buffer` warnings (real boat)

If planning works at first then stops with `observation buffer has not been updated` or
`Message Filter dropping message … earlier than all the data in the transform cache`, the
Airy point cloud header stamp is lagging odometry/TF by tens of seconds. Nav2 needs
`/scan` header time aligned with `/odom` / TF. The launch file runs
`scan_stamp_sync` to publish `/scan` with the node clock; ensure `use_lidar_clock: false` in
`frontseat/config/rslidar_airy/airy.yaml` as well.

## Dependencies

Installed via `src/docker/install_ros2_ws_deps.sh` (`ros-humble-navigation2`, `nav2-smac-planner`, `pointcloud-to-laserscan`, etc.).
