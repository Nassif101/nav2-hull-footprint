"""The example robot with sliders for its arm, hull_footprint_node and RViz showing the footprint and both zones.

    ros2 launch hull_footprint_ros example.launch.py [gui:=false] [rviz:=false]

gui:=false publishes the arm at zero (joint_state_publisher) instead of the slider window; rviz:=false skips RViz.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("hull_footprint_ros")
    urdf = os.path.join(get_package_share_directory("hull_footprint"), "example", "example_robot.urdf")
    with open(urdf, encoding="utf-8") as stream:
        robot_description = stream.read()
    gui = LaunchConfiguration("gui")
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true", description="slider window for the arm joints"),
            DeclareLaunchArgument("rviz", default_value="true", description="start RViz"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", condition=IfCondition(gui)),
            Node(package="joint_state_publisher", executable="joint_state_publisher", condition=UnlessCondition(gui)),
            Node(
                package="hull_footprint_ros",
                executable="hull_footprint_node",
                name="hull_footprint_node",
                output="screen",
                parameters=[os.path.join(share, "config", "example.yaml"), {"robot_description": robot_description}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", os.path.join(share, "rviz", "example.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
        ]
    )
