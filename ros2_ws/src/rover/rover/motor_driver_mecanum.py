#!/usr/bin/env python3
"""
Mecanum motor driver: turns Twist commands into four wheel outputs.

Drives an Arduino UNO over USB ("uno"), or a PCA9685 directly over I2C: brushed DC
motors behind an H-bridge shield ("hbridge") or reversible RC speed controllers ("esc").
See config/motor_driver_config.yaml.

With the UNO it also reads the wheel encoders and publishes
  wheel/odom      nav_msgs/Odometry  wheel odometry, fused with the laser by the EKF
  joint_states    sensor_msgs/JointState  measured wheel angles and speeds (rad, rad/s)
  wheel/command   sensor_msgs/JointState  commanded wheel speeds (rad/s), to compare
and warns when a wheel falls behind its command or its encoder counts backwards.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from rover.mecanum import WHEEL_JOINTS, WHEELS, Kinematics, WheelOdometry, normalise

ESC_FREQUENCY = 50  # Hz
ESC_PERIOD_US = 1e6 / ESC_FREQUENCY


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
                ("encoder_counts_per_rev", 1980.0),
                ("encoder_sign", [1, 1, 1, 1]),
                ("odom_frame", "odom"),
                ("base_frame", "base_footprint"),
                ("odom_twist_variance", [0.01, 0.04, 0.03]),
                ("lag_warning", 0.6),
                ("motion_matrix", [0.0] * 12),
            ],
        )

        self.kinematics = Kinematics(
            self.p("wheel_radius"),
            self.p("half_wheelbase") + self.p("half_track"),
            self.p("motion_matrix"),
        )

        self.mode = self.p("output_mode")
        if self.mode not in ("uno", "hbridge", "esc"):
            raise ValueError(
                f"output_mode must be 'uno', 'hbridge' or 'esc', got {self.mode}"
            )

        if self.mode == "uno":
            from rover.uno_link import UnoLink

            self.uno = UnoLink(self.p("uno_port"), self.get_logger(), self.on_encoders)
            self.odometry = WheelOdometry()
            self.previous = None  # (session, counts per wheel, stamp) of last report
            self.encoders_silent = 0  # status bits from the UNO
            self.tracking = [1.0] * 4  # smoothed measured / commanded, per wheel
            self.direction_votes = [0] * 4
            self.reported_backwards = set()
            self.odom_pub = self.create_publisher(Odometry, "wheel/odom", 10)
            self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
            self.command_pub = self.create_publisher(JointState, "wheel/command", 10)
            self.create_timer(0.01, self.uno.poll)  # encoder reports arrive at 10 Hz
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
        model = "measured motion" if self.kinematics.calibrated else "ideal mecanum"
        self.get_logger().info(f"Mecanum motor driver started ({self.mode}, {model})")

    def p(self, name):
        """Read a parameter value."""
        return self.get_parameter(name).value

    def callback(self, msg):
        """Translate a Twist into four wheel outputs."""
        self.last_cmd = self.get_clock().now()
        sx, sy, sw = self.p("axis_sign")
        wheels = self.kinematics.wheels(
            sx * msg.linear.x, sy * msg.linear.y, sw * msg.angular.z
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

    def on_encoders(self, counts, status, session, stamp):
        """Turn an encoder report from the UNO into odometry and wheel checks."""
        self.encoders_silent = status & 0x0F
        mine = [counts[motor - 1] for motor in self.p("uno_motors")]
        previous, self.previous = self.previous, (session, mine, stamp)
        if previous is None or previous[0] != session:
            return  # first report, or the UNO restarted its counts
        dt = stamp - previous[2]
        if not 0.02 < dt < 0.5:
            return  # stalled link: no trustworthy speed over this gap

        per_count = 2 * math.pi / self.p("encoder_counts_per_rev")
        turned = [
            (now - before) * per_count * enc * sign
            for now, before, enc, sign in zip(
                mine, previous[1], self.p("encoder_sign"), self.p("wheel_sign")
            )
        ]
        if any(abs(t) / dt > 3 * self.p("max_wheel_speed") for t in turned):
            self.get_logger().warn("Ignoring an implausible encoder jump")
            return

        self.odometry.update(turned, dt, self.kinematics)
        self.check_wheels()
        self.publish_odometry()

    def check_wheels(self):
        """Warn about wheels that lag their command or whose encoder counts backwards."""
        top = self.p("max_wheel_speed")
        commanded = [o * top for o in self.outputs]
        lagging = []
        for i, (want, got) in enumerate(zip(commanded, self.odometry.speeds)):
            if abs(want) < 0.05 * top:
                self.tracking[i] = 1.0  # too slow to judge; restart when it speeds up
                continue
            ratio = got / want  # negative = turning the other way
            self.tracking[i] += 0.3 * (ratio - self.tracking[i])
            if self.tracking[i] < self.p("lag_warning"):
                lagging.append(f"{WHEELS[i]} {self.tracking[i]:.0%}")
            if abs(got) > 0.5:
                self.direction_votes[i] += 1 if ratio > 0 else -1
                self.direction_votes[i] = max(-20, min(20, self.direction_votes[i]))
            if self.direction_votes[i] <= -15 and i not in self.reported_backwards:
                self.reported_backwards.add(i)
                self.get_logger().error(
                    f"The {WHEELS[i]} encoder counts backwards: flip its "
                    f"encoder_sign in motor_driver_config.yaml (entry {i + 1})"
                )
        if lagging:
            self.get_logger().warn(
                "Wheels behind their command (measured/commanded): "
                + ", ".join(lagging),
                throttle_duration_sec=2.0,
            )

    def publish_odometry(self):
        """Publish the wheel odometry and the wheel joint states."""
        stamp = self.get_clock().now().to_msg()
        odom = self.odometry

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.p("odom_frame")
        msg.child_frame_id = self.p("base_frame")
        msg.pose.pose.position.x = odom.x
        msg.pose.pose.position.y = odom.y
        msg.pose.pose.orientation.z = math.sin(odom.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(odom.yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = odom.twist[:2]
        msg.twist.twist.angular.z = odom.twist[2]
        # A wheel without encoder signal reads as standing still: then the wheel
        # odometry is wrong, so tell the EKF to all but ignore it.
        doubt = 100.0 if self.encoders_silent else 1.0
        var_x, var_y, var_yaw = (v * doubt for v in self.p("odom_twist_variance"))
        msg.twist.covariance[0] = var_x
        msg.twist.covariance[7] = var_y
        msg.twist.covariance[35] = var_yaw
        for i in (14, 21, 28):  # z, roll, pitch: unused in 2D
            msg.twist.covariance[i] = 1e3
        for i, var in zip((0, 7, 35), (0.1, 0.1, 0.2)):  # drifts: not fused
            msg.pose.covariance[i] = var
        for i in (14, 21, 28):
            msg.pose.covariance[i] = 1e3
        self.odom_pub.publish(msg)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = WHEEL_JOINTS
        joints.position = list(odom.angles)
        joints.velocity = list(odom.speeds)
        self.joint_pub.publish(joints)

        command = JointState()
        command.header.stamp = stamp
        command.name = WHEEL_JOINTS
        command.velocity = [o * self.p("max_wheel_speed") for o in self.outputs]
        self.command_pub.publish(command)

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
