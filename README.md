# Mecanum UGV: SLAM + Nav2

A ROS 2 stack for a four-wheel **mecanum** (omnidirectional) ground robot: Gazebo
simulation, SLAM mapping, Nav2 navigation, teleop, autonomous frontier exploration
and WiFi heatmapping, plus a driver for real hardware.

**ROS 2 Jazzy** • **Gazebo Harmonic** • Ubuntu 24.04, natively or in Docker

It is the holonomic sibling of
[ackermann-rover-slam-nav2](https://github.com/KartikKrishnan05/ackermann-rover-slam-nav2).

> **Status:** simulation works. The real robot (Jetson Orin Nano, RPLIDAR A3, Arduino
> UNO motor shield, ~5 kg battery) drives, maps and navigates. Strafing was unreliable
> until 2026-12-14, when the battery was moved to the centre: see
> [Balance the load](#balance-the-load).

## Quick start: native Ubuntu 24.04

For the simulation and the real robot. Installs ROS 2 Jazzy if needed, all
dependencies, and builds the workspace:

```bash
git clone https://github.com/KartikKrishnan05/mecanum-ugv-slam-nav2.git
cd mecanum-ugv-slam-nav2
./install.sh
source ros2_ws/install/setup.bash        # in every new terminal
ros2 launch rover simulation.launch.py nav2:=False
```

Use either this or Docker for a given checkout: the two builds share `ros2_ws/build`.

## Quick start: Docker

Needs [Docker Engine](https://docs.docker.com/engine/install/ubuntu/), with your user
in the `docker` group. ROS and Gazebo are installed inside the image.

```bash
git clone https://github.com/KartikKrishnan05/mecanum-ugv-slam-nav2.git
cd mecanum-ugv-slam-nav2

xhost +local:docker       # let the container open windows
./build.sh                # build the image (slow the first time)
./run.sh                  # start the container
docker exec -it mecanum-ugv-container bash
```

Inside the container:

```bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch rover simulation.launch.py nav2:=False
```

Then drive it from a second container shell:

```bash
ros2 run rover teleop_keyboard
```

| Key | Motion |
| --- | --- |
| `w` / `s` | forward / back |
| `a` / `d` | strafe left / right |
| `q` / `e` | rotate left / right |
| `space` or `k` | stop |

**First check:** pressing `a` should slide the robot left without turning. Close the
keyboard teleop before using Nav2: it publishes continuously and outranks Nav2.

## Simulation modes

| Goal | Command |
| --- | --- |
| Drive only | `ros2 launch rover simulation.launch.py nav2:=False` |
| Navigate the saved map (AMCL) | `ros2 launch rover simulation.launch.py` |
| Build a map by hand | `ros2 launch rover simulation.launch.py slam:=True nav2:=False` |
| Map and navigate together | `ros2 launch rover simulation.launch.py slam:=True nav2:=True` |
| Explore autonomously | the line above, then `ros2 run rover frontier_explorer --ros-args -p use_sim_time:=true` |
| Check every move goes straight | `nav2:=False`, then `ros2 run rover drive_test` |

Send goals with **2D Goal Pose** / **Nav2 Goal** in RViz.

More launch arguments:

| Argument | Default | |
| --- | --- | --- |
| `headless` | `False` | Gazebo server only, no windows (no RViz either) |
| `payload_x`, `payload_y` | `0.0` | Where the battery sits, m from the centre (forward, left) |
| `roller_grip`, `roller_drag` | `0.8`, `0.1` | Floor friction; carpet is about `0.4`, `0.3` |
| `nav2_params` | `config/nav2_sim.yaml` | Try the robot's Nav2 settings, e.g. `config/nav2_slam_hardware.yaml` with `slam:=True` |

## How it works

```text
Nav2 controller -> cmd_vel_nav -> velocity_smoother -> collision_monitor -> cmd_vel_safe --+
teleop ----------> cmd_vel ----------------------------------------------------------------+-> twist_mux -> cmd_vel_mux
                                                                                           (teleop wins)
cmd_vel_mux -> twist_stamper -> mecanum_drive_controller -> Gazebo wheels     (simulation)
cmd_vel_mux -> motor_driver_mecanum -> USB -> Arduino UNO -> 4 motors         (hardware)
```

### Robot model

`urdf/rover_core.xacro` reproduces the omnidrive car kit: slotted cross-shaped plate,
97 mm mecanum wheels and JGB37-520 motors. Set `finish` in that file to `black` or
`silver`. The LiDAR deck and the orange front marker are additions.

Dimensions were estimated from the kit's assembly video; check them against yours.
The battery and Jetson are modelled as one 5.3 kg box on the plate (`payload_*`
arguments above).

| | |
| --- | --- |
| Wheel radius | 0.0485 m |
| Wheelbase / track | 0.276 m / 0.236 m |
| Navigation footprint | 0.39 × 0.34 m |

Simulating every roller is slow and unstable, so each wheel collides as a **sphere
with directional friction**: full grip along the contact roller's axis, none across
it. This is the approach of Gazebo's own
[mecanum example](https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/mecanum_drive.sdf)
and the [gz_ros2_control demo](https://github.com/ros-controls/gz_ros2_control/tree/jazzy/gz_ros2_control_demos).

### Kinematics

In [`rover/mecanum.py`](ros2_ws/src/rover/rover/mecanum.py), shared by the motor
driver and the calibration tools. With wheel radius $r$ and $L$ = half wheelbase +
half track = 0.256 m:

```text
front_left  = (vx - vy - L*wz) / r      front_right = (vx + vy + L*wz) / r
rear_left   = (vx + vy - L*wz) / r      rear_right  = (vx - vy + L*wz) / r
```

### What changed from the Ackermann rover

| | Ackermann | Mecanum |
| --- | --- | --- |
| Controller | `ackermann_steering_controller` | `mecanum_drive_controller` |
| Planner | Smac Hybrid-A* (turning radius) | Smac 2D (none needed) |
| Path follower | Regulated Pure Pursuit | MPPI, `Omni` model |
| AMCL motion model | Differential | Omni |
| Laser odometry (rf2o) | forward speed only | forward and lateral speed |
| Teleop | throttle + steering | forward + strafe + rotate |
| Motor driver | 1 ESC + servo | 4 wheels, with a command timeout |
| Nav2 safety output | `cmd_vel_nav` (looped back into the smoother) | `cmd_vel_safe` |

## Hardware

> Put the robot **on blocks, wheels in the air**, for the first run.

1. Mount the wheels so the rollers form an **X seen from above**. The wrong
   arrangement drives straight but will not strafe or rotate properly. Put the
   battery in the **centre** ([why](#balance-the-load)).
2. Stack the motor shield on the Arduino UNO, with the motors on M1 = front left,
   M2 = rear left, M3 = rear right, M4 = front right and the encoders plugged in.
   Connect the UNO to the computer by USB and the battery to the shield. With the battery
   off, run `./firmware/flash.sh` once to upload the motor controller.
   `config/motor_driver_config.yaml` has the geometry, and `output_mode` for driving a
   PCA9685 over I²C instead (bus 7 = Jetson Orin Nano header pins 3 and 5).
3. Calibrate, in this order (each tool explains itself and can write its result into
   the config; restart the stack afterwards):

   | Tool | Robot | Finds | Writes |
   | --- | --- | --- | --- |
   | `ros2 run rover wheel_calibration` | wheels in the air, motor driver stopped | which shield port drives which wheel, and which way | `uno_motors`, `wheel_sign`, `encoder_sign` |
   | `ros2 run rover lidar_alignment` | squared up facing a wall, LiDAR running | which way the LiDAR faces | `config/lidar_mount.yaml` `yaw` |
   | `ros2 run rover drive_test --ros-args -p odom_topic:=/odom_rf2o` | on the floor, ~1 m free, whole stack running | whether every move (forward, strafe, diagonal, turn) goes where it is told | nothing: PASS/FAIL |
   | `ros2 run rover motion_calibration` | on the floor, motor driver stopped | how the floor really responds, slip included | `motion_matrix` (optional) |

   Measure the LiDAR's x and z with a tape into `config/lidar_mount.yaml`.
4. If your geometry differs, also update `urdf/rover_core.xacro`,
   `config/ros2_controllers.yaml` and the footprints in `config/nav2_*.yaml`.

Natively, `install.sh` grants access to the LiDAR, motor board and gamepad (log out and
back in once). With Docker, `build.sh` and `run.sh` enable device passthrough when the
hostname is `rover-robot`, or with `ROVER_HW=1 ./build.sh` / `ROVER_HW=1 ./run.sh`.

> Without the UNO, `i2c_bus: 7` is right for a Jetson Orin Nano; a Raspberry Pi uses 1.
> On a PC such a bus belongs to the machine itself: find your USB-I²C adapter with
> `i2cdetect -l` **before** starting the
> motor driver.

```bash
ros2 launch rover twist_mux.launch.py                  # shell 1
ros2 launch rover motor_driver.launch.py               # shell 2
ros2 launch rover teleop.launch.py mode:=joystick      # shell 3 (or mode:=keyboard)
ros2 launch rover hardware.launch.py mode:=slam_nav    # shell 4
```

Or start all four in one tmux session (natively), which keeps running if SSH drops:

```bash
./rover.sh slam_nav            # mode (default idle), then teleop: keyboard (default) | joystick | none
./rover.sh                     # reattach later
./rover.sh stop                # Ctrl-C every node, then close the session
```

Keys typed in the bottom-right pane drive the robot. `Ctrl-b d` detaches,
`Ctrl-b` + arrow changes pane, `Ctrl-b n` switches to a spare shell window. The
layout is in [`.tmuxinator.yml`](.tmuxinator.yml).

| `mode` | Runs |
| --- | --- |
| `idle` | LiDAR and laser odometry |
| `mapping` | + SLAM |
| `nav` | + Nav2 on the saved map `maps/3rdfloor_office.yaml` |
| `slam_nav` | + SLAM and Nav2 together; use with `frontier_explorer` |

### Balance the load

The battery weighs about twice as much as the rest of the robot, so where it sits
decides how the weight spreads over the four wheels. A mecanum wheel only pushes
along its rollers, and only as hard as it is pressed onto the floor: with the battery
off-centre the light wheels slip, and a strafe drifts, swings round or even goes the
wrong way. Driving forward still looks fine, which makes it easy to blame something
else. (The LiDAR yaw in `lidar_mount.yaml` was "measured" from such crabbing drives;
re-measure it with `lidar_alignment`.)

The simulation shows it. Same carpet-like floor (`roller_grip:=0.4 roller_drag:=0.3`),
`ros2 run rover drive_test`:

| Battery | Strafe left | Strafe right | Diagonals |
| --- | --- | --- | --- |
| centred | straight | straight | straight |
| 3 cm forward, 2 cm left | straight | straight | straight |
| 8 cm forward, 5 cm left | went backwards, 97° off | 82° off, turning 70°/m | did not move |

On a grippy floor (the defaults) even the off-centre battery passes. Keep the battery
within a few cm of the centre, and low. If strafing ever goes bad again, the
Nav2 configs describe a car-like fallback (`motion_model: "DiffDrive"`).

### Saving a Map

Once you have driven (or [autonomously explored](#frontier-explorer))
the area and the live map looks complete, persist it to disk. With the SLAM
stack still running (`mode:=mapping` or `slam_nav`), open another container
shell (`docker exec -it mecanum-ugv-container bash`) and run **one** of:

```bash
# Option A — Nav2 map_saver: writes the .pgm + .yaml pair used for nav/AMCL mode.
ros2 run nav2_map_server map_saver_cli -f ~/my_map --ros-args -p save_map_timeout:=20.0
# produces ~/my_map.pgm and ~/my_map.yaml

# Option B — SLAM Toolbox serialization: also writes a .posegraph + .data pair
# that can be reloaded by SLAM Toolbox to continue mapping or localize.
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/workspace/ros2_ws/src/rover/maps/my_map'}}"
```

To use a saved map for localization, copy the `.pgm`/`.yaml` pair into
[`maps/`](ros2_ws/src/rover/maps), rebuild (`colcon build --symlink-install`),
and start with `mode:=nav map:=<full path to my_map.yaml>` (`./rover.sh nav` uses
the default, `maps/3rdfloor_office.yaml`).

> **Map directory:** [`maps/`](ros2_ws/src/rover/maps) holds many historical
> captures; superseded ones live under `maps/outdated/`. The canonical static
> map for `mode:=nav` is `3rdfloor_office.yaml`. Prefer descriptive, dated names
> for new maps so the "current" one stays obvious.


## Tests

The maths, the UNO protocol, the tools' scoring and the configs' consistency have
unit tests that need no robot:

```bash
cd ros2_ws/src/rover && python3 -m pytest test
```

## Frontier explorer

Repeatedly drives to the edge of the known map until nothing reachable is left, then
returns to its starting pose. To send it home early:

```bash
ros2 topic pub --once /frontier_explorer/return_home std_msgs/msg/Empty {}
```

### Key Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `min_frontier_size` | `10` | Minimum cluster size (cells) for a frontier to be considered. |
| `min_frontier_distance` | `1.0 m` | Ignore frontiers closer than this to the rover. |
| `goal_max_dist_cells` | `10` | How far (pixels) the goal point may sit from the frontier boundary. |
| `goal_blacklist_radius` | `0.5 m` | Matches goals against the blacklist and detects whether the active frontier still exists. |
| `nav_timeout` | `90 s` | Cancel + blacklist a goal that takes too long. |
| `stuck_dist_m` / `stuck_timeout_s` | `0.15 m` / `8 s` | Stuck-detection thresholds. |
| `done_ticks_threshold` | `5` | Consecutive empty ticks before exploration is declared finished. |
| `nav2_startup_delay` | `3.0 s` | Startup grace period. |
| `direction_switch_pause` | `3.0 s` | Cooldown between goals. |

### Interface

| Direction | Topic / Action | Type |
| --- | --- | --- |
| Subscribe | `/map` | `nav_msgs/OccupancyGrid` |
| Subscribe | `/frontier_explorer/return_home` | `std_msgs/Empty` |
| Publish | `cmd_vel` | `geometry_msgs/Twist` (used only by the optional wiggle) |
| Action client | `navigate_to_pose` | `nav2_msgs/NavigateToPose` |
| TF | `map → base_link` | Robot pose lookup |

## WiFi Heatmap

**1. Grant network capabilities** (inside the Docker container):

```bash
sudo setcap -r /usr/bin/python3.12
sudo setcap cap_net_admin+ep /usr/sbin/iwconfig
sudo setcap cap_net_admin+ep /usr/sbin/iw
```

**2. Log signal values** (check the WiFi interface name first with `iwconfig 2>&1`):

```bash
python3 wifi_signal_logger_ros2.py --interface wlan0 --interval 1.0 --output wifi_signal_log.csv
```

**3. Generate the heatmap:**

```bash
python3 wifi_heatmap.py wifi_signal_log.csv \
    --map  /workspace/ros2_ws/install/rover/share/rover/maps/3rd_floor_run1.pgm \
    --yaml /workspace/ros2_ws/install/rover/share/rover/maps/3rd_floor_run1.yaml \
    --radius 0.5 \
    --save wifi_heatmap.png
```

**4. View the image** — copy it out of the container, then onto your device:

```bash
# Container → Jetson
docker cp <container_name>:/workspace/ros2_ws/src/rover/rover/wifi_mapper/wifi_heatmap.png ~/wifi_heatmap.png

# Jetson → your machine
scp <user>@<jetson-ip>:~/wifi_heatmap.png ~/wifi_heatmap.png

# Open it
xdg-open ~/wifi_heatmap.png
```

