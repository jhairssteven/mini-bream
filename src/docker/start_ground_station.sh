#!/usr/bin/env bash
set -eo pipefail

# Generate Cyclone DDS config for ground station (wifi interface or IP bind).
write_cyclonedds_config() {
  local out="/tmp/cyclonedds.ground.runtime.xml"
  local iface="${GROUND_IFACE:-}"
  local address="${GROUND_DDS_ADDRESS:-}"
  local iface_xml

  if [[ -n "${iface}" ]]; then
    iface_xml="<NetworkInterface name=\"${iface}\" multicast=\"false\"/>"
  elif [[ -n "${address}" ]]; then
    iface_xml="<NetworkInterface address=\"${address}\" multicast=\"false\"/>"
  else
    iface_xml="<NetworkInterface autodetermine=\"true\" priority=\"default\" multicast=\"false\"/>"
  fi

  cat > "${out}" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain>
    <General>
      <Interfaces>
        ${iface_xml}
      </Interfaces>
      <!-- Unicast only. Multicast data overruns the travel router's 100 Mbps port. -->
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>
      <Peers>
        <!-- Only hosts that answer ARP. A dead peer blocks the UDP socket. -->
        <Peer address="127.0.0.1"/> <!-- same-host processes; multicast is off -->
        <Peer address="192.168.0.101"/> <!-- Pi -->
        <Peer address="192.168.0.102"/> <!-- Jetson -->
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
  export CYCLONEDDS_URI="file://${out}"
  echo "[ground_station] CYCLONEDDS_URI=${CYCLONEDDS_URI} (iface=${iface:-none}, address=${address:-auto})"
}

write_cyclonedds_config

source /opt/ros/humble/setup.bash

# Build packages from the GS-local mounted workspace
cd /workspace/ros2_ws
_gs_pkgs=()
[[ -d src/frontseat ]] && _gs_pkgs+=(frontseat)
[[ -d src/molo_msgs ]] && _gs_pkgs+=(molo_msgs)
[[ -d src/molo_live_viz ]] && _gs_pkgs+=(molo_live_viz)
if ((${#_gs_pkgs[@]})); then
  if colcon build --packages-select "${_gs_pkgs[@]}" --symlink-install; then
    echo "[ground_station] built: ${_gs_pkgs[*]}"
  else
    echo "[ground_station] WARNING: colcon build failed for ${_gs_pkgs[*]}" >&2
  fi
fi
set +u
source /workspace/ros2_ws/install/setup.bash
set -u

# Humble + workspace overlay are already in ~/.bashrc via Dockerfile.ground_station.
# CYCLONEDDS_URI is runtime-generated (iface/address), so persist it for docker-exec shells.
if [[ -n "${CYCLONEDDS_URI:-}" ]]; then
  _gs_dds_line="export CYCLONEDDS_URI=${CYCLONEDDS_URI}"
  grep -qxF "${_gs_dds_line}" ~/.bashrc 2>/dev/null || echo "${_gs_dds_line}" >> ~/.bashrc
fi

echo "[ground_station] live plots: ros2 run molo_live_viz live_bridge  →  http://127.0.0.1:8767/"

# Local robot_description for RViz RobotModel (TF and odom come from Pi over DDS).
if ! pgrep -f '[r]obot_state_publisher' >/dev/null 2>&1; then
  ros2 launch frontseat robot_description.launch.py &
  sleep 2
fi

RVIZ_CONFIG="${RVIZ_CONFIG:-/workspace/docker/config/molo_autonomy.rviz}"
RVIZ_ARGS=()
if [[ "${USE_SIM_TIME:-0}" == "1" ]]; then
  RVIZ_ARGS+=(--ros-args -p use_sim_time:=true)
fi
exec rviz2 -d "${RVIZ_CONFIG}" "${RVIZ_ARGS[@]}"
