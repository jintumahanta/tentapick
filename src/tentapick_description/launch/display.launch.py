"""Look at the robot in RViz and move every joint with sliders:  ros2 launch tentapick_description display.launch.py"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    d = get_package_share_directory("tentapick_description")
    rd = ParameterValue(Command(["xacro ", os.path.join(d, "urdf", "tentapick.urdf.xacro"), " sim:=false"]), value_type=str)
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": rd}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(d, "config", "view.rviz")]),
    ])
