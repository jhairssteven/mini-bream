# Virtual joystick

Drive the boat from a phone or laptop browser on the boat WiFi. The page is a
single stick. While it is armed, those commands override autonomy. Disarming,
closing the page, or losing the link hands the motors back.

## Who has the motors

Three commands can reach the ESCs. `pwm_daemon` is the only process that writes PWM. `motor_controller` chooses which ROS command is forwarded to it.

```mermaid
flowchart LR
    subgraph Physical["Physical joystick"]
        Xbox["Xbox on the ground station"]
        Serial["joy_to_serial"]
        Xbox --> Serial
    end

    subgraph Virtual["Virtual joystick"]
        Page["Browser stick and Arm button"]
        Node["virtual_joystick"]
        Page -->|"WebSocket"| Node
    end

    subgraph Auto["Autonomy"]
        Planner["Waypoint or MPC controller"]
    end

    Serial -->|"radio frames"| Rx["radio_rx"]
    Rx -->|"UDP source radio"| Daemon["pwm_daemon"]

    Node -->|"/joystick/*"| Mux["motor_controller"]
    Planner -->|"/thrusters/*/thrust_cmd"| Mux
    Mux -->|"UDP source ros"| Daemon

    Daemon -->|"scaled PWM"| Esc["Left and right ESCs"]
```

`pwm_daemon` keeps the newest radio packet and the newest ROS packet, then picks one:

1. Radio, when the physical deadman is held and the packet is younger than `radio_timeout_s` (0.25 s on the Pi).
2. ROS, when that packet is younger than `ros_timeout_s` (0.5 s).
3. Stop, thrust 0, when neither packet is fresh.

The ROS packet is one stream. `motor_controller` fills it:

1. `/joystick/left_thrust_cmd` and `/joystick/right_thrust_cmd`, while `/joystick/armed` is true and a joystick message arrived within `joystick_timeout_s` (0.5 s).
2. Otherwise `/thrusters/left/thrust_cmd` and `/thrusters/right/thrust_cmd` from autonomy.
3. On the change from joystick back to autonomy, one zero command, then autonomy.

An armed virtual stick therefore replaces autonomy and still loses to the physical radio. Releasing the on-screen stick publishes zero and keeps the override, so the boat stays stopped. Disarm, a closed page, or a lost link drops `/joystick/armed` and autonomy's topics are forwarded again. If the radio deadman is also held, the daemon uses the radio for that whole time.

## Two max_thrust settings

They apply at different stages. The virtual-joystick parameter does not replace the device-profile ceiling.

| Setting | Where | What it scales |
| --- | --- | --- |
| Launch parameter `max_thrust` | `virtual_joystick.launch.py`, default `1.0` | Virtual stick only. The page slider is a fraction of this value. |
| `max_thrust` | `src/teleop/devices/rpi.json`, currently `0.7` | Every command inside `pwm_daemon`, after the source is chosen: radio, virtual joystick, and autonomy. |

A stick command of `1.0` means "full authority allowed by the daemon." The daemon then multiplies by the device value:

```text
ESC fraction = command × devices/rpi.json max_thrust
```

With the Pi file at `0.7`:

| Page slider | Launch `max_thrust` | Command on `/joystick/*` | PWM after the daemon |
| --- | --- | --- | --- |
| 100% | 1.0 | 1.0 | 0.70 |
| 50% (page default) | 1.0 | 0.5 | 0.35 |
| 100% | 0.5 | 0.5 | 0.35 |

The same `0.7` cap applies when the physical joystick or autonomy is the active source. Lowering the launch parameter limits only the browser. It cannot raise the ESC past the device ceiling, and raising the launch parameter above `1.0` has no effect because the node clamps it to `1.0`.

## Turn it on

The page is off unless `VIRTUAL_JOYSTICK=1` is set in `src/docker/.env`:

```bash
VIRTUAL_JOYSTICK=1
```

Then start the Pi stack as usual:

```bash
cd src/docker
./mini_bream_env.sh start pi
```

`start_frontseat.sh` builds `joystick_control` with the rest of the Pi
workspace. With `VIRTUAL_JOYSTICK=1` it also starts `ros2 launch
joystick_control virtual_joystick.launch.py` in a tmux session named
`virtual_joystick`, next to `motor_control` and `rel_pos_heading`. Leave the
variable unset, or set it to anything other than `1`, and that session is not
created. The package is still installed, so you can launch it by hand.

Watch the session:

```bash
docker exec -it mini_bream_frontseat tmux attach -t virtual_joystick
```

Detach with `Ctrl-b` then `d`. The log line prints the URL, for example
`http://192.168.0.100:8088/`.

## Drive

1. Join the boat WiFi.
2. Open `http://<pi-address>:8088/` in the browser.
3. Set **Max thrust**. It starts at 50% of the launch-file ceiling.
4. Tap **Arm**. The page turns red and this browser owns the motors.
5. Drag a stick. The left stick drives the left motor and the right stick
   drives the right motor. Up is positive thrust, down is negative.
6. Let go of a stick to zero that motor. The override stays on, so autonomy
   does not resume while you are armed.
7. Tap **Disarm** to publish zero once and give `/thrusters/left/thrust_cmd`
   and `/thrusters/right/thrust_cmd` back to autonomy.

A second phone cannot take over until the first one disarms or disconnects.
If the page stalls or the phone sleeps, the node disarms after
`command_timeout_s` (0.8 s) and `motor_controller` returns to autonomy.

## Topics

| Topic | Type | Meaning |
| --- | --- | --- |
| `/joystick/left_thrust_cmd` | `std_msgs/Float32` | Left command in [-1, 1] |
| `/joystick/right_thrust_cmd` | `std_msgs/Float32` | Right command in [-1, 1] |
| `/joystick/armed` | `std_msgs/Bool` | True while this page holds the override |

`motor_controller` uses the joystick values only when `/joystick/armed` is
true and a joystick message arrived within `joystick_timeout_s` (0.5 s).
Otherwise it forwards `/thrusters/*/thrust_cmd`.

## Launch without the Pi script

From a sourced workspace on a machine that shares DDS with `motor_controller`:

```bash
ros2 launch joystick_control virtual_joystick.launch.py
```

Parameters in `launch/virtual_joystick.launch.py`:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `host` | `0.0.0.0` | Web server bind address |
| `port` | `8088` | Web server port |
| `max_thrust` | `1.0` | Virtual-stick gain in [0, 1]. The page slider scales this. `pwm_daemon` still multiplies the result by `devices/rpi.json` `max_thrust` |
| `command_timeout_s` | `0.8` | Disarm if the browser stops sending |
| `publish_hz` | `20.0` | Rate of `/joystick/*` publishes |
