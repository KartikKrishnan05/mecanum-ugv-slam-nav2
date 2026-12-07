"""
Launch the mecanum motor driver (PCA9685, four wheels).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription


def generate_launch_description():
    """Generate launch description for motor drivers."""
    # Configuration Path
    config_path = os.path.join(
        get_package_share_directory("rover"),
        "config",
        "motor_driver_config.yaml",
    )

    motor_driver_node = Node(
        package="rover",
        executable="motor_driver_mecanum",
        name="motor_driver_mecanum",
        parameters=[config_path],
    )

    return LaunchDescription([motor_driver_node])
