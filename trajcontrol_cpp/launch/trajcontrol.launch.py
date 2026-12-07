"""Needle trajectory control: needle_tip_node and trajcontrol_node.

Needs the robot (smart_template_cpp robot.launch.py with needle_type:=smartneedle) and the needle
shape (FBGS-ROS2-pipeline fbg_shape_pipeline.launch.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("trajcontrol_cpp"), "config", "trajcontrol.yaml")
    insertion_step = LaunchConfiguration("insertion_step")
    return LaunchDescription([
        DeclareLaunchArgument("insertion_step", default_value="5.0", description="Insertion step [mm]"),
        Node(
            package="trajcontrol_cpp",
            executable="needle_tip_node",
            name="needle_tip",
            output="screen",
            parameters=[config],
        ),
        Node(
            package="trajcontrol_cpp",
            executable="trajcontrol_node",
            name="trajcontrol",
            output="screen",
            emulate_tty=True,
            # As a float, so that insertion_step:=5 works too (the node does not accept an integer)
            parameters=[config, {"insertion_step": ParameterValue(insertion_step, value_type=float)}],
        ),
    ])
