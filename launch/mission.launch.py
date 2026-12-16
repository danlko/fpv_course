import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    course = get_package_share_directory("fpv_course")
    return LaunchDescription([
        DeclareLaunchArgument("smoothing", default_value="-1"),
        Node(
            package="fpv_course",
            executable="mission",
            output="screen",
            parameters=[
                os.path.join(course, "config", "mission.yaml"),
                {
                    "use_sim_time": True,
                    "smoothing": ParameterValue(
                        LaunchConfiguration("smoothing"), value_type=int
                    ),
                },
            ],
        ),
    ])
