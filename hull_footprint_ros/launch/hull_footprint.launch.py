"""Start hull_footprint_node with a parameter file and the robot's URDF (both default to the example robot)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    urdf_file = LaunchConfiguration("urdf_file").perform(context)
    with open(urdf_file, encoding="utf-8") as stream:
        robot_description = stream.read()
    return [
        Node(
            package="hull_footprint_ros",
            executable="hull_footprint_node",
            name="hull_footprint_node",
            namespace=LaunchConfiguration("namespace").perform(context),
            output="screen",
            parameters=[
                LaunchConfiguration("params_file").perform(context),
                {
                    "robot_description": robot_description,
                    "use_sim_time": LaunchConfiguration("use_sim_time").perform(context) == "true",
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(get_package_share_directory("hull_footprint_ros"), "config", "example.yaml"),
                description="hull_footprint_node parameter file",
            ),
            DeclareLaunchArgument(
                "urdf_file",
                default_value=os.path.join(get_package_share_directory("hull_footprint"), "example", "example_robot.urdf"),
                description="the robot's URDF (plain URDF, not xacro)",
            ),
            DeclareLaunchArgument("namespace", default_value="", description="the node's namespace"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=_node),
        ]
    )
