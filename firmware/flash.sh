#!/bin/bash
# Build the motor controller and upload it to the UNO. Run on the Jetson, with the
# motor battery off and the motor driver stopped.
set -e
cd "$(dirname "$(readlink -f "$0")")"
port=${1:-/dev/mecanum_uno}

if [ ! -e "$port" ]; then
    echo "No UNO at $port. Check the USB cable with lsusb, and that install.sh has run." >&2
    exit 1
fi
if pgrep -f motor_driver_mecanum > /dev/null; then
    echo "Stop the motor driver first (Ctrl-C in its terminal)." >&2
    exit 1
fi

export PATH="$HOME/.local/bin:$PATH"
if ! command -v arduino-cli > /dev/null; then
    mkdir -p ~/.local/bin
    curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh |
        BINDIR=~/.local/bin sh
fi
if ! arduino-cli core list | grep -q '^arduino:avr'; then
    arduino-cli core update-index
    arduino-cli core install arduino:avr
fi

# The real device: avrdude and arduino-cli don't all accept symlinks
port=$(readlink -f "$port")
arduino-cli compile --fqbn arduino:avr:uno uno_motor_controller
arduino-cli upload --fqbn arduino:avr:uno --port "$port" uno_motor_controller
echo "Done: the UNO is now the motor controller."
