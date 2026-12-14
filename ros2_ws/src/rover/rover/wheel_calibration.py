#!/usr/bin/env python3
"""
Find which UNO motor port drives which wheel, and which way it and its encoder turn.

Spins each motor port in turn, asks which wheel moved and which way, and reads the
encoder. Prints uno_motors, wheel_sign and encoder_sign for motor_driver_config.yaml
(and can write them there), with axis_sign [1, 1, 1].

"Front" is the end the robot should drive towards on a forward command (w in the
keyboard teleop): base_link +x, the direction the LiDAR odometry calls forward.
A wheel turns "forward" when it would push the robot that way, i.e. the top of the
wheel moves towards the front.

Run on the Jetson with the motor driver stopped and the wheels off the ground:
    ros2 run rover wheel_calibration
"""

import os
import re
import sys
import time

WHEELS = ["front_left", "front_right", "rear_left", "rear_right"]
ANSWERS = {"fl": 0, "fr": 1, "rl": 2, "rr": 3}
SPEED = 0.3  # share of full speed
SPIN_S = 2.0


class Log:
    """Minimal logger for UnoLink."""

    def info(self, text, **_):
        print(text)

    def warn(self, text, **_):
        print("warning:", text)

    def error(self, text, **_):
        print("error:", text)


def ask(prompt, choices):
    """Ask until one of choices is typed."""
    while True:
        answer = input(prompt).strip().lower()
        if answer in choices:
            return answer
        print(f"  type one of: {', '.join(choices)}")


def config_path(name="motor_driver_config.yaml"):
    """
    A config file of the rover package, in the source tree so edits last.

    With `colcon build --symlink-install` the installed file links to the source.
    """
    from ament_index_python.packages import get_package_share_directory

    installed = os.path.join(get_package_share_directory("rover"), "config", name)
    return os.path.realpath(installed)


def write_config(path, values):
    """Replace the given `key: [...]` lines, keeping comments and layout."""
    text = open(path).read()
    for key, value in values.items():
        line = f"{key}: [{', '.join(str(v) for v in value)}]"
        text, count = re.subn(
            rf"^(\s*){key}:\s*\[[^\]]*\]", rf"\g<1>{line}", text, flags=re.M
        )
        if count != 1:
            raise RuntimeError(f"found {count} '{key}' lines in {path}")
    open(path, "w").write(text)


def main():
    """Entry point."""
    from rover.uno_link import UnoLink

    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/mecanum_uno"
    latest = {}

    def on_report(counts, status, session, stamp):
        latest["counts"] = counts

    uno = UnoLink(port, Log(), on_report)

    def run(speeds, seconds):
        """Send speeds for a while (the UNO stops after 0.3 s without a command)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            uno.send(speeds)
            time.sleep(0.05)

    print(__doc__.split("Run on")[0])
    input("Wheels off the ground and motor battery on? Press Enter to start. ")
    print("Connecting to the UNO ...")
    run([0.0] * 4, 3.0)
    if not uno.ready:
        print("The UNO does not answer. Is the motor driver still running?")
        return 1

    found = {}  # wheel index -> (motor port, wheel_sign, encoder_sign)
    try:
        for motor in range(1, 5):
            input(f"\nM{motor}: press Enter, then watch which wheel turns. ")
            before = latest["counts"][motor - 1]
            speeds = [0.0] * 4
            speeds[motor - 1] = SPEED
            run(speeds, SPIN_S)
            run([0.0] * 4, 0.5)
            moved = latest["counts"][motor - 1] - before
            wheel = ANSWERS[ask("  Which wheel turned? (fl/fr/rl/rr) ", ANSWERS)]
            if wheel in found:
                print(f"  {WHEELS[wheel]} was already M{found[wheel][0]}; start again.")
                return 1
            way = ask("  Forward (f) or backward (b)? ", ["f", "b"])
            if moved == 0:
                print(f"  No encoder counts from M{motor}: check its encoder cable.")
                encoder = 1
            else:
                encoder = 1 if moved > 0 else -1
                print(f"  encoder: {moved:+d} counts")
            found[wheel] = (motor, 1 if way == "f" else -1, encoder)
    except KeyboardInterrupt:
        print()
        return 1
    finally:
        run([0.0] * 4, 0.3)

    values = {
        "uno_motors": [found[w][0] for w in range(4)],
        "wheel_sign": [found[w][1] for w in range(4)],
        "encoder_sign": [found[w][2] for w in range(4)],
        "axis_sign": [1, 1, 1],
    }
    print("\nFor config/motor_driver_config.yaml ([front_left, front_right, rear_left, rear_right]):")
    for key, value in values.items():
        print(f"    {key}: {value}")
    path = config_path()
    if ask(f"\nWrite these to {path}? (y/n) ", ["y", "n"]) == "y":
        write_config(path, values)
        print("Written. Restart the motor driver to use them.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
