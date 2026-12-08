#!/usr/bin/env python3
"""
Joystick teleop for the mecanum UGV.

Left stick: drive forward/back and strafe. Right stick: rotate. Any button: stop.
"""

import os
import struct

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

EVENT_SIZE = 8
EVENT_BUTTON = 0x01
EVENT_AXIS = 0x02
EVENT_INIT = 0x80  # synthetic events sent when the device is opened


class JoystickTeleop(Node):
    """ROS2 Node for Joystick Teleoperation."""

    def __init__(self):
        super().__init__("joystick_teleop")

        self.declare_parameters(
            namespace="",
            parameters=[
                ("joy_dev", "/dev/input/js0"),
                ("max_joystick_value", 32767.0),
                ("deadzone", 0.08),
                ("forward_limit", 0.65),
                ("backward_limit", 0.4),
                ("strafe_limit", 0.4),
                ("rotate_limit", 1.0),
                ("axis_forward", 1),
                ("axis_strafe", 0),
                ("axis_rotate", 2),
            ],
        )

        self.axes = {}
        self.was_moving = False
        self.fd = None
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)

        joy_dev = self.p("joy_dev")
        if not os.path.exists(joy_dev):
            self.get_logger().error(f"Joystick not found at {joy_dev}")
            return

        self.fd = os.open(joy_dev, os.O_RDONLY | os.O_NONBLOCK)
        # 20 Hz republishing keeps twist_mux and the motor watchdog alive while
        # the stick is held still (the kernel only sends events on change).
        self.create_timer(0.05, self.update)
        self.get_logger().info(f"Joystick Node Started on {joy_dev}")

    def p(self, name):
        """Read a parameter value."""
        return self.get_parameter(name).value

    def read_events(self):
        """Drain all pending joystick events."""
        while True:
            try:
                buf = os.read(self.fd, EVENT_SIZE)
            except BlockingIOError:
                return
            except OSError:
                # Unplugged: fail safe.
                self.get_logger().error("Joystick lost", throttle_duration_sec=2.0)
                self.axes.clear()
                return
            if len(buf) < EVENT_SIZE:
                return
            _, value, ev_type, num = struct.unpack("IhBB", buf)
            if ev_type & EVENT_AXIS and not ev_type & EVENT_INIT:
                self.axes[num] = value / self.p("max_joystick_value")
            elif ev_type == EVENT_BUTTON and value == 1:
                self.get_logger().warn("EMERGENCY STOP")
                self.axes.clear()
                self.was_moving = True  # force one zero command out

    def axis(self, param):
        """Axis value with deadzone; positive = forward / left / CCW."""
        value = -self.axes.get(self.p(param), 0.0)
        return value if abs(value) > self.p("deadzone") else 0.0

    def update(self):
        """Publish while the sticks are deflected, plus one final stop."""
        self.read_events()
        forward = self.axis("axis_forward")
        strafe = self.axis("axis_strafe")
        rotate = self.axis("axis_rotate")
        moving = any((forward, strafe, rotate))

        if moving or self.was_moving:
            twist = Twist()
            limit = "forward_limit" if forward > 0 else "backward_limit"
            twist.linear.x = forward * self.p(limit)
            twist.linear.y = strafe * self.p("strafe_limit")
            twist.angular.z = rotate * self.p("rotate_limit")
            self.pub.publish(twist)
        # Staying silent when centred lets Nav2 take over through twist_mux.
        self.was_moving = moving


def main(args=None):
    """Node entry point."""
    rclpy.init(args=args)
    node = JoystickTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        if node.fd is not None:
            os.close(node.fd)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
