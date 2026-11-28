# Custom mission overlays

YAML files here patch controller configs so `mpc.build_mission_path` builds a
polyline from `waypoints.points` instead of the default lemniscate (or other
parametric `waypoints.trajectory`).

```
tools/mission_editor.html  →  Download YAML  →  missions/<name>.yaml
                                      ↓
                    ./run_real_boat.sh --overlay ../missions/<name>.yaml
                                      ↓
                         results/<timestamp>/<CONTROLLER>/
                         (config.yaml, ref_path.csv, log.csv, plots/)
```

When `waypoints.points` is present, the trajectory block from the base YAML is
ignored. Coordinates are local ENU meters; with `relative_to_start: true` they
are offset to the boat’s start position at activation.

## Overlay schema

```yaml
waypoints:
  relative_to_start: true
  points:
    - {x: 0.0, y: 0.0}
    - {x: 15.0, y: 5.0}
path:
  closed: false
  resample_step_m: 0.4
  cruise_speed_mps: 0.30
  smooth_dubins: true
```

| File | Role |
|------|------|
| `example_open_polyline.yaml` | Minimal open sample |
| `zigzag_open_30m.yaml` | Distinctive ~36 m zig-zag used for the GS smoke test |

## Editor (draw → save / load)

1. Open [`../tools/mission_editor.html`](../tools/mission_editor.html) in a browser (no server required).
2. Click the canvas (local ENU meters: +x East, +y North) to add waypoints.
3. Use **Undo** / **Clear**, toggle **Closed path**, and adjust resample / cruise / Dubins.
4. **Download YAML** → save under `missions/` (or anywhere).
5. **Load YAML** re-imports an overlay for further editing.

## Run with controllers

Prereq (sim): clean open_water Gazebo + autonomy (see each package README /
`ground_speed_mpc_ilos/ensure_clean_sim.sh`).

From inside `mini_bream_autonomy`:

```bash
# Ground-speed MPC → ILOS
cd /workspace/ros2_ws/src/molo_wpt_follower/ground_speed_mpc_ilos
./run_real_boat.sh --platform sim --overlay ../missions/zigzag_open_30m.yaml
./run_real_boat.sh --platform sim --overlay ../missions/zigzag_open_30m.yaml --smoke

# ILOS-only
cd /workspace/ros2_ws/src/molo_wpt_follower/ilos_boat
./run_real_boat.sh --platform sim --overlay ../missions/example_open_polyline.yaml

# H0 baseline
cd /workspace/ros2_ws/src/molo_wpt_follower/h0_boat
./run_real_boat.sh --platform sim --overlay ../missions/example_open_polyline.yaml
```

**Results (sim):**

| Controller | Directory |
|------------|-----------|
| GS-MPC-ILOS | `ground_speed_mpc_ilos/results/<timestamp>/GS_MPC_ILOS/` |
| ILOS | `ilos_boat/results/<timestamp>/…` |
| H0 | `h0_boat/results/<timestamp>/…` |

Each run should contain `config.yaml` (with `waypoints.points`), `ref_path.csv`,
`log.csv`, and `plots/` (e.g. `overview.png`). If plots are missing, from the
controller package:

```bash
python3 plot_gs_results.py results/<timestamp>/GS_MPC_ILOS   # GS package
```

## Bayesian optimization / `--tune`

**Do not** pass these mission overlays to `--tune` / BO campaigns.
Tuning (`tune_gs.py`, lemniscate `reference_path.py`, `gs_base.yaml` defaults)
keeps the lemniscate geometry fixed so trials stay comparable. Custom missions
are for evaluation / demos via `--overlay` on a normal (non-tune) run only.

## Smoke test record

Command (inside autonomy):

```bash
cd /workspace/ros2_ws/src/molo_wpt_follower/ground_speed_mpc_ilos
./run_real_boat.sh --platform sim --overlay ../missions/zigzag_open_30m.yaml --smoke
```

Results (2026-10-26 smoke):

- Path: `ground_speed_mpc_ilos/results/20261026T173615Z/GS_MPC_ILOS/`
- Confirmed: `waypoints.points` (6 zig-zag vertices) in `config.yaml`,
  `ref_path.csv` span ≈ 36×12 m (not lemniscate), non-empty `log.csv`,
  and `plots/overview.png` (plus `thrusters.png`, `inner_loops.png`).
  Smoke window is short → completion ≪ 80%, so automatic plotting was
  skipped; plots were generated with:
  `python3 plot_gs_results.py results --only 20261026T173615Z`
