#!/bin/bash
# Native install on Ubuntu 24.04 (no Docker): ROS 2 Jazzy, every dependency of the
# workspace (simulation and hardware), then the build. Safe to run again.
set -e
cd "$(dirname "$(readlink -f "$0")")"

. /etc/os-release
if [ "$VERSION_ID" != "24.04" ]; then
    echo "ROS 2 Jazzy needs Ubuntu 24.04; this is $PRETTY_NAME." >&2
    exit 1
fi

# apt reports failure if any unrelated package on the system is half-configured,
# so don't abort on it: `rosdep check` below decides whether the install worked.
apt_install() { sudo apt-get install -y "$@" || echo ">>> apt reported errors, continuing"; }

sudo apt-get update
if ! apt-cache show ros-jazzy-ros-base > /dev/null 2>&1; then
    apt_install curl ca-certificates
    version=1.3.0
    curl -fL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$version/ros2-apt-source_$version.noble_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    sudo apt-get update
fi
apt_install ros-jazzy-ros-base ros-dev-tools i2c-tools joystick tmux tmuxinator
source /opt/ros/jazzy/setup.bash

[ -e /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths ros2_ws/src --ignore-src --rosdistro jazzy -y -r || true
rosdep check --from-paths ros2_ws/src --ignore-src --rosdistro jazzy

# Robot devices: LiDAR and motor UNO (dialout), direct motor board (i2c), gamepad (input)
user=$(id -un)
for group in dialout i2c input; do
    sudo groupadd -f -r $group
    sudo usermod -aG $group "$user"
done
if [ -d /etc/udev/rules.d ]; then
    sudo cp ros2_ws/src/rplidar_ros/scripts/rplidar.rules firmware/99-mecanum-uno.rules \
        /etc/udev/rules.d/
    sudo udevadm control --reload 2> /dev/null || true
    sudo udevadm trigger --subsystem-match=tty 2> /dev/null || true
fi

# A build made inside Docker records /workspace paths, which breaks this one.
cache=ros2_ws/build/rplidar_ros/CMakeCache.txt
if [ -f $cache ] && ! grep -q "$PWD/ros2_ws/build" $cache; then
    echo ">>> Removing the workspace build made at another path (e.g. in Docker)"
    rm -rf ros2_ws/build ros2_ws/install ros2_ws/log
fi
cd ros2_ws
colcon build --symlink-install

echo
echo "Done. In every new terminal:  source $PWD/install/setup.bash"
echo "To use the robot hardware, log out and back in once (group changes)."
