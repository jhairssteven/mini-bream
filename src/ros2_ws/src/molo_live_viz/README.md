# molo_live_viz

Live Plotly viewer for controller telemetry over WiFi field links.

**Boat / Orin (autonomy):** controllers publish `molo_msgs/ControllerTelemetry` on
`/molo_mpc/telemetry` (BEST_EFFORT). That machine only needs `molo_msgs` built.

**Ground station:** run this bridge on the GS PC (same `ROS_DOMAIN_ID` / Cyclone
peers as the boat). In the field the workspace is synced separately
(`mini_bream_sync.sh gs`); `start_ground_station.sh` builds `molo_msgs` +
`molo_live_viz` into the GS-local `install/`. Do not expect to reuse Jetson’s
`install/` — that path is not shared across hosts.

```bash
# inside mini_bream_ground_station (after source install/setup.bash)
ros2 run molo_live_viz live_bridge
# http://127.0.0.1:8767/  or  http://<gs-ip>:8767/
```

Transport is short-poll JSON (`GET /api/history`), not EventSource and not
roslibjs/rosbridge. That keeps the GS stack small (one topic, one browser page)
and avoids long-lived HTTP buffering. roslibjs would need `rosbridge_suite` on
the GS and is better when you want a general ROS topic debugger in the browser.

On a single-machine sim laptop both containers see the same bind-mounted
`ros2_ws`, so an autonomy build can accidentally satisfy GS — that does **not**
apply in the field.

Offline CSV browsing remains in `molo_wpt_follower/tools/serve_results_viewer.py` (port 8766).
