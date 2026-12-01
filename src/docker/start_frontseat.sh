#!/bin/bash
# Build frontseat and start motor/RTK launch files in detached tmux sessions.
# joystick_control is always installed so `ros2 launch` can find it.
# VIRTUAL_JOYSTICK=1 also starts that launch in a session named virtual_joystick.
# Any other value leaves the session off.
# MOCK_GPS=1 replaces both u-blox receivers with mock_dual_gps (indoor tests).
set -eo pipefail

source /opt/ros/humble/setup.bash

colcon build --packages-select frontseat joystick_control --symlink-install

grep -qxF 'source /workspace/ros2_ws/install/setup.bash' ~/.bashrc || \
  echo 'source /workspace/ros2_ws/install/setup.bash' >> ~/.bashrc

source /workspace/ros2_ws/install/setup.bash

start_launch() {
  local session="$1"
  local package="$2"
  local launch_file="$3"
  shift 3
  local extra=("$@")

  if tmux has-session -t "$session" 2>/dev/null; then
    echo "[frontseat] tmux session '$session' already exists — skipping"
    return
  fi

  tmux new-session -d -s "$session" \
    "bash -lc 'source /opt/ros/humble/setup.bash && \
               source /workspace/ros2_ws/install/setup.bash && \
               exec ros2 launch ${package} ${launch_file} ${extra[*]}'"
  echo "[frontseat] started tmux session '$session' → ${package} ${launch_file} ${extra[*]}"
}

start_launch motor_control frontseat motor_control.launch.py
if [[ "${MOCK_GPS:-0}" == "1" ]]; then
  echo "[frontseat] MOCK_GPS=1: simulating both GPS receivers and NAV-RELPOSNED"
  start_launch rel_pos_heading frontseat rel_pos_heading.launch.py use_mock_gps:=true
else
  start_launch rel_pos_heading frontseat rel_pos_heading.launch.py
fi

if [[ "${VIRTUAL_JOYSTICK:-0}" == "1" ]]; then
  start_launch virtual_joystick joystick_control virtual_joystick.launch.py
else
  echo "[frontseat] virtual joystick disabled (VIRTUAL_JOYSTICK is not 1)"
fi

echo "[frontseat] sessions: $(tmux ls 2>/dev/null || echo none)"

if [[ -t 0 ]]; then
  exec bash
else
  exec sleep infinity
fi
