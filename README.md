# Mecanum UGV: SLAM + Nav2

A ROS 2 stack for a four-wheel **mecanum** (omnidirectional) ground robot: Gazebo
simulation, SLAM mapping, Nav2 navigation, teleop, autonomous frontier exploration
and WiFi heatmapping, plus a driver for real hardware.

**ROS 2 Jazzy** • **Gazebo Harmonic** • Ubuntu 24.04, natively or in Docker

It is the holonomic sibling of
[ackermann-rover-slam-nav2](https://github.com/KartikKrishnan05/ackermann-rover-slam-nav2).

**Rover files and documentation:** [OneDrive folder](https://onedrive.live.com/?id=%2Fpersonal%2Fe7037d9b1b4cf216%2FDocuments%2F%E6%96%87%E6%A1%A3&listurl=%2Fpersonal%2Fe7037d9b1b4cf216%2FDocuments&redeem=aHR0cHM6Ly8xZHJ2Lm1zL3UvYy9lNzAzN2Q5YjFiNGNmMjE2L0lRQm5ZaEx4VE45TlJySDhwSVVHNFdtTEFmNlMtSWl2dU5ORnMwcHBXeHp0Z2VnP2U9dnpFbmRo&ga=1),
where all the information about the rover is stored.

## Current state

As of 8 December 2026:

| Part | State |
| --- | --- |
| Simulation | Works |
| Driving the real robot | Works: Jetson Orin Nano → USB → Arduino UNO → motor shield |
| Turning on the floor | **Not working yet** |
| Stronger encoder loop | Did not fix turning. Next: [check the motor speed and the wheel mounting](#if-the-robot-turns-badly) |
| Motor type | Probably 110 rpm, and configured that way, but not confirmed ([how to check](#check-the-motor-speed)) |
| Odometry | From the LiDAR only (rf2o). The encoders control wheel speed but are not used for odometry |

Possible next step: combine wheel odometry, rf2o and a gyro with `robot_localization`.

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

Send goals with **2D Goal Pose** / **Nav2 Goal** in RViz.

## How it works

```text
Nav2 controller -> cmd_vel_nav -> velocity_smoother -> collision_monitor -> cmd_vel_safe --+
teleop ----------> cmd_vel ----------------------------------------------------------------+-> twist_mux -> cmd_vel_mux
                                                                                           (teleop wins)
cmd_vel_mux -> twist_stamper -> mecanum_drive_controller -> Gazebo wheels     (simulation)
cmd_vel_mux -> motor_driver_mecanum -> USB -> Arduino UNO -> 4 motors         (hardware)
                                                  ^             |
                                                  +-- encoders -+
```

On the real robot the LiDAR feeds rf2o (odometry), SLAM Toolbox or AMCL (position on the
map) and Nav2 (obstacles). The collision monitor only protects Nav2 driving, **not
teleop**.

### Wheel speed control

The motor driver sends each wheel's speed to the UNO. 25 times a second, the UNO compares
it with the encoder and adjusts the PWM:

- A wheel held back by the floor gets more power, up to 100%.
- A wheel with no encoder signal for 1 s is eased off, to protect the motor and shield.
  Its extra power is then limited until its encoder counts again; turning the wheel by
  hand is enough.
- The motors stop if the UNO hears nothing from the computer for 0.3 s.

The settings are at the top of
[`uno_motor_controller.ino`](firmware/uno_motor_controller/uno_motor_controller.ino).
Encoders cannot see a wheel slip: if the wheels turn at the right speed but the robot
does not, that is slip.

### Robot model

`urdf/rover_core.xacro` reproduces the omnidrive car kit: slotted cross-shaped plate,
97 mm mecanum wheels and JGB37-520 motors. Set `finish` in that file to `black` or
`silver`. The LiDAR deck and the orange front marker are additions.

Dimensions were estimated from the kit's assembly video; check them against yours.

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

With wheel radius $r$ and $L$ = half wheelbase + half track = 0.256 m:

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
   arrangement drives straight but will not strafe or rotate properly.
2. Stack the motor shield on the Arduino UNO and plug in the motors and encoders:

   | Wheel | Shield port | Encoder pins |
   | --- | --- | --- |
   | Front left | M1 | D8, D9 |
   | Rear left | M2 | D6, D7 |
   | Rear right | M3 | D3, D2 |
   | Front right | M4 | D5, D4 |

   Connect the UNO to the computer by USB and the battery to the shield, then
   [upload the firmware](#upload-the-firmware).
   `config/motor_driver_config.yaml` has the geometry, and `output_mode` for driving a
   PCA9685 over I²C instead (bus 7 = Jetson Orin Nano header pins 3 and 5).
3. Test forward, strafe and rotate. Flip `wheel_sign` for any wheel spinning backwards,
   or `axis_sign` if a whole direction (e.g. forward/back) is reversed.
4. [Check the motor speed](#check-the-motor-speed).
5. Set the LiDAR position in `launch/hardware/hardware.launch.py`.
6. If your geometry differs, also update `urdf/rover_core.xacro`,
   `config/ros2_controllers.yaml` and the footprints in `config/nav2_*.yaml`.

Natively, `install.sh` grants access to the LiDAR, motor board and gamepad (log out and
back in once). With Docker, `build.sh` and `run.sh` enable device passthrough when the
hostname is `rover-robot`, or with `ROVER_HW=1 ./build.sh` / `ROVER_HW=1 ./run.sh`.

> Without the UNO, `i2c_bus: 7` is right for a Jetson Orin Nano; a Raspberry Pi uses 1.
> On a PC such a bus belongs to the machine itself: find your USB-I²C adapter with
> `i2cdetect -l` **before** starting the
> motor driver.

### Upload the firmware

Needed once, and again whenever `firmware/` changes. Run it on the Jetson, from an
up-to-date checkout, with the **motor battery off** and the motor driver stopped:

```bash
./firmware/flash.sh
```

Any message about `/dev/ttyUSB0` or `ttyUSB1` can be ignored. Those numbers can swap, so
the robot uses the fixed names `/dev/mecanum_uno` and `/dev/rplidar`.

### Check the motor speed

`max_wheel_speed` is how fast the wheels turn at full power, in rad/s. It is not a speed
limit: **a lower number drives faster**. It must match the motors:

| Motor label | `max_wheel_speed` | If set to the other value |
| --- | --- | --- |
| 333 rpm | 34.9 | about 3× too fast, up to 1.7 m/s |
| 110 rpm | 11.5 (current setting) | about 3× too slow, weak turns |

No label? With `max_wheel_speed` at 11.5, put the **wheels in the air**, close teleop, start `twist_mux`
and the motor driver, and run the wheels for 10 seconds:

```bash
ros2 topic pub -r 10 -t 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

About 10 turns of a wheel means 110 rpm; about 30 means 333 rpm. To try a value until the
driver restarts (it needs the decimal point: `33.0`, not `33`):

```bash
ros2 param set /motor_driver_mecanum max_wheel_speed 34.9
```

To keep it, edit `config/motor_driver_config.yaml` on the robot and restart the driver.

### Run the robot

```bash
ros2 launch rover twist_mux.launch.py                  # shell 1
ros2 launch rover motor_driver.launch.py               # shell 2
ros2 launch rover teleop.launch.py mode:=joystick      # shell 3 (or mode:=keyboard)
ros2 launch rover hardware.launch.py mode:=slam_nav    # shell 4
```

| `mode` | Runs |
| --- | --- |
| `idle` | LiDAR and laser odometry |
| `mapping` | + SLAM |
| `nav` | + Nav2 on the saved map `maps/3rdfloor_office.yaml` |
| `slam_nav` | + SLAM and Nav2 together; use with `frontier_explorer` |

### Troubleshooting

| Problem | Try |
| --- | --- |
| Turns badly | [If the robot turns badly](#if-the-robot-turns-badly) |
| Jerks when starting a turn | Lower `STALL_RAMP` in the firmware from 1.5 to about 0.8, and upload it again |
| Slow in every direction | [Check the motor speed](#check-the-motor-speed) |
| "No encoder signal from M…" | Wheel blocked, motor battery off, or encoder unplugged |
| "The UNO is not answering" | Upload the firmware |
| "Cannot open the UNO" | Check the USB cable, and `ls -l /dev/mecanum_uno` |

### If the robot turns badly

**1. Check the motor speed.** Do this with the wheels in the air: if the motors are really
333 rpm, the current setting drives about 3× too fast. See
[Check the motor speed](#check-the-motor-speed).

**2. Check how the wheels are mounted.** Look down from above. The rollers on top of the
wheels must point towards the middle of the robot, forming an X:

```text
  CORRECT (X)          WRONG (diamond)
     front                 front
    \     /               /     \

    /     \               \     /
```

With a diamond the robot still drives straight, but barely turns at any power or encoder
setting. To fix it, swap the left and right wheels, both front and back.

**3. Still bad?** Note the following:

- What the wheels do on the floor: stuck, slow, or spinning while the robot stays put
  (spinning means they slip, which the encoders cannot see).
- The sizes printed by `flash.sh`: about 12042 and 585 bytes is the stronger encoder loop,
  11764 and 581 the old firmware.
- Any "No encoder signal from M…" warnings in the motor driver's terminal.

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
and point `mode:=nav` at it. Note the hardware launch currently hardcodes
`maps/3rdfloor_office.yaml` as the static map
([`hardware.launch.py`](ros2_ws/src/rover/launch/hardware/hardware.launch.py)) —
update that path (or swap the file) to load a different map.

> **Map directory:** [`maps/`](ros2_ws/src/rover/maps) holds many historical
> captures; superseded ones live under `maps/outdated/`. The canonical static
> map for `mode:=nav` is `3rdfloor_office.yaml`. Prefer descriptive, dated names
> for new maps so the "current" one stays obvious.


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

