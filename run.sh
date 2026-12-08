#!/bin/bash
# ==============================================================================
# Docker Run Script
# 
# Launches the container with specific configurations for Hardware or Simulation.
# Handles mounting volumes, X11 forwarding, and device access.
# ==============================================================================

ROS_WS_LOCAL="$PWD/ros2_ws"
ROS_WS_CONTAINER="/workspace/ros2_ws"
IMAGE_NAME=${1:-'mecanum-ugv:jazzy-harmonic'}
CONTAINER_NAME=${2:-'mecanum-ugv-container'}

# Create a runtime directory for XDG (necessary for some GUI applications in Docker)
XDG_RUNTIME_DIR_HOST="/tmp/runtime-dockeruser"
mkdir -p $XDG_RUNTIME_DIR_HOST
chmod 700 $XDG_RUNTIME_DIR_HOST

# Initialize empty hardware arguments
HW_ARGS=""


# --- Hardware Specific Flags (rover-robot) ---
if [ "$HOSTNAME" = "rover-robot" ] || [ "$ROVER_HW" = "1" ]; then
    echo ">>> Hardware Setup Detected (rover-robot)"
    
    # Ensure I2C permissions on the host/container bridge
    if [ -e /dev/i2c-1 ]; then
        echo ">>> Setting I2C permissions..."
        sudo chmod 666 /dev/i2c-1
        I2C_DEV="--device=/dev/i2c-1"
    fi

    if [ -e /dev/input/js0 ]; then
        JS_DEV="--device=/dev/input/js0"
    else
        echo ">>> WARNING: No joystick detected at /dev/input/js0. Controller will not be available!"
    fi

    if ls /dev/gpiochip* > /dev/null 2>&1; then
        sudo chmod 666 /dev/gpiochip*
    fi

    GPIO_DEV=""
    [ -e /dev/gpiochip0 ] && GPIO_DEV="--device=/dev/gpiochip0"

    if [ -e /dev/ttyUSB0 ]; then
        LIDAR_DEV="--device=/dev/ttyUSB0"
    else
        echo ">>> WARNING: No LiDAR detected at /dev/ttyUSB0!"
    fi

    # /etc/timezone is not present on every Ubuntu 24.04 install
    TZ_ARGS=""
    for f in /etc/localtime /etc/timezone; do
        [ -e $f ] && TZ_ARGS="$TZ_ARGS --mount type=bind,src=$f,dst=$f,readonly"
    done

    HW_ARGS="--privileged \
             $LIDAR_DEV \
             $JS_DEV \
             $I2C_DEV \
             $GPIO_DEV \
             --group-add dialout \
             --group-add input \
             --group-add 997 \
             $TZ_ARGS"
else
    echo ">>> Simulation/Laptop Setup Detected"
fi

# X11 cookie: absent on Wayland/headless hosts, where `xhost +local:docker` suffices
XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"
XAUTH_ARGS=""
if [ -f "$XAUTH_FILE" ]; then
    XAUTH_ARGS="--mount type=bind,src=$XAUTH_FILE,dst=/home/dockeruser/.Xauthority"
fi

set -x

# --- Run Command ---
docker run -d -it \
    --name=$CONTAINER_NAME \
    --user=dockeruser \
    --net=host \
    --ipc=host \
    --mount type=bind,src=$ROS_WS_LOCAL,dst=$ROS_WS_CONTAINER \
    --mount type=bind,src=/tmp/.X11-unix/,dst=/tmp/.X11-unix \
    $XAUTH_ARGS \
    --mount type=bind,src=$XDG_RUNTIME_DIR_HOST,dst=$XDG_RUNTIME_DIR_HOST \
    --env XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR_HOST \
    --env DISPLAY=$DISPLAY \
    --env TERM \
    $HW_ARGS \
    $IMAGE_NAME \
    tail -f /dev/null

set +x