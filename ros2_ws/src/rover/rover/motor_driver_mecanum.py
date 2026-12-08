#!/usr/bin/env python3
"""
Mecanum motor driver: turns Twist commands into four wheel outputs.

Drives an Arduino UNO over USB ("uno"), or a PCA9685 directly over I2C: brushed DC
motors behind an H-bridge shield ("hbridge") or reversible RC speed controllers ("esc").
See config/motor_driver_config.yaml.
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

ESC_FREQUENCY = 50  # Hz
ESC_PERIOD_US = 1e6 / ESC_FREQUENCY


def mecanum_inverse_kinematics(vx, vy, wz, radius, lever):
    """
    Return wheel speeds in rad/s as [front_left, front_right, rear_left, rear_right].

    :param lever: half wheelbase + half track width (m).
    """
    return [
        (vx - vy - lever * wz) / radius,
        (vx + vy + lever * wz) / radius,
        (vx + vy - lever * wz) / radius,
        (vx - vy + lever * wz) / radius,
    ]


def normalise(wheels, max_speed):
    """Scale to [-1, 1]. Over-speed shrinks all wheels, keeping the direction."""
    scale = max(max_speed, max(abs(w) for w in wheels))
    return [w / scale for w in wheels]


class PCA9685:
    """16-channel, 12-bit PWM chip, via Ubuntu's python3-smbus."""

    MODE1 = 0x00
    LED0 = 0x06
    PRE_SCALE = 0xFE
    SLEEP = 0x10
    AUTO_INCREMENT = 0x20
    CLOCK = 25e6  # Hz

    def __init__(self, bus, address):
        # Imported here so the kinematics above can be used without the hardware.
        from smbus import SMBus

        self.bus = SMBus(bus)
        self.address = address

    def set_pwm_frequency(self, freq):
        """Set the frequency (24-1526 Hz) shared by all channels."""
        # The prescaler can only be written while the oscillator sleeps.
        self.bus.write_byte_data(self.address, self.MODE1, self.SLEEP)
        prescale = round(self.CLOCK / (4096 * freq)) - 1
        self.bus.write_byte_data(self.address, self.PRE_SCALE, prescale)
        self.bus.write_byte_data(self.address, self.MODE1, self.AUTO_INCREMENT)
        time.sleep(0.001)  # oscillator start-up

    def set_pwm(self, channel, value):
        """Set a channel's on-time (0-4095)."""
        self.bus.write_i2c_block_data(
            self.address, self.LED0 + 4 * channel, [0, 0, value & 0xFF, value >> 8]
        )


class MecanumMotorDriver(Node):
    """ROS 2 node driving four mecanum wheels."""

    def __init__(self):
        super().__init__("motor_driver_mecanum")

        self.declare_parameters(
            namespace="",
            parameters=[
                ("wheel_radius", 0.0485),
                ("half_wheelbase", 0.138),
                ("half_track", 0.118),
                ("max_wheel_speed", 34.9),
                ("cmd_timeout", 0.5),
                ("axis_sign", [1, 1, 1]),
                ("wheel_sign", [1, 1, 1, 1]),
                ("i2c_bus", 1),
                ("i2c_address", 0x60),
                ("output_mode", "hbridge"),
                ("uno_port", "/dev/mecanum_uno"),
                ("uno_motors", [1, 4, 2, 3]),
                ("in1_channels", [8, 13, 10, 15]),
                ("in2_channels", [9, 12, 11, 14]),
                ("pwm_frequency", 1000),
                ("min_duty", 0.15),
                ("esc_channels", [0, 1, 2, 3]),
                ("neutral_us", 1500.0),
                ("fwd_start_us", 1550.0),
                ("fwd_max_us", 2000.0),
                ("rev_start_us", 1450.0),
                ("rev_max_us", 1000.0),
            ],
        )

        self.mode = self.p("output_mode")
        if self.mode not in ("uno", "hbridge", "esc"):
            raise ValueError(
                f"output_mode must be 'uno', 'hbridge' or 'esc', got {self.mode}"
            )

        if self.mode == "uno":
            from rover.uno_link import UnoLink

            self.uno = UnoLink(self.p("uno_port"), self.get_logger())
        else:
            self.device = PCA9685(self.p("i2c_bus"), self.p("i2c_address"))
            self.device.set_pwm_frequency(
                ESC_FREQUENCY if self.mode == "esc" else self.p("pwm_frequency")
            )

        self.last_cmd = None  # None = currently stopped by the watchdog
        self.outputs = [0.0] * 4
        self.stop_motors()

        self.create_subscription(Twist, "cmd_vel_mux", self.callback, 10)
        self.create_timer(0.05, self.watchdog)
        self.get_logger().info(f"Mecanum motor driver started ({self.mode})")

    def p(self, name):
        """Read a parameter value."""
        return self.get_parameter(name).value

    def callback(self, msg):
        """Translate a Twist into four wheel outputs."""
        self.last_cmd = self.get_clock().now()
        sx, sy, sw = self.p("axis_sign")
        wheels = mecanum_inverse_kinematics(
            sx * msg.linear.x,
            sy * msg.linear.y,
            sw * msg.angular.z,
            self.p("wheel_radius"),
            self.p("half_wheelbase") + self.p("half_track"),
        )
        self.write(normalise(wheels, self.p("max_wheel_speed")))

    def watchdog(self):
        """Stop when commands dry up (twist_mux goes silent on timeout)."""
        if self.last_cmd is not None:
            age = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
            if age > self.p("cmd_timeout"):
                self.last_cmd = None
                self.stop_motors()
                return
        if self.mode == "uno":
            self.write(self.outputs)  # the UNO stops unless it keeps hearing from us

    def write(self, outputs):
        """Send normalised wheel outputs (-1..1) to the board."""
        self.outputs = outputs
        if self.mode == "uno":
            motors = [0.0] * 4
            for value, sign, motor in zip(
                outputs, self.p("wheel_sign"), self.p("uno_motors")
            ):
                motors[motor - 1] = value * sign if abs(value) >= 0.01 else 0.0
            self.uno.send(motors)
            return
        for i, (value, sign) in enumerate(zip(outputs, self.p("wheel_sign"))):
            value *= sign
            if abs(value) < 0.01:
                value = 0.0
            if self.mode == "esc":
                self.write_esc(i, value)
            else:
                self.write_hbridge(i, value)

    def write_hbridge(self, i, value):
        """PWM one H-bridge input and hold the other low."""
        in1, in2 = self.p("in1_channels")[i], self.p("in2_channels")[i]
        duty = 0
        if value:
            floor = self.p("min_duty")
            duty = int((floor + abs(value) * (1.0 - floor)) * 4095)
        active, idle = (in1, in2) if value >= 0 else (in2, in1)
        self.device.set_pwm(idle, 0)  # low first, so both are never driven
        self.device.set_pwm(active, duty)

    def write_esc(self, i, value):
        """Send a servo pulse to one ESC."""
        if value > 0:
            start, end = self.p("fwd_start_us"), self.p("fwd_max_us")
        elif value < 0:
            start, end = self.p("rev_start_us"), self.p("rev_max_us")
        else:
            start = end = self.p("neutral_us")
        pulse = start + abs(value) * (end - start)
        self.device.set_pwm(
            self.p("esc_channels")[i], int(pulse / ESC_PERIOD_US * 4096)
        )

    def stop_motors(self):
        """Stop all four wheels."""
        self.write([0.0] * 4)


def main(args=None):
    """Node entry point."""
    rclpy.init(args=args)
    node = MecanumMotorDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_motors()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
