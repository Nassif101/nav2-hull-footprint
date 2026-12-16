"""Start hull_footprint_node with a parameter file and the robot's URDF."""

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
            DeclareLaunchArgument("params_file", description="hull_footprint_node parameter file"),
            DeclareLaunchArgument("urdf_file", description="the robot's URDF (plain URDF, not xacro)"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=_node),
        ]
    )
