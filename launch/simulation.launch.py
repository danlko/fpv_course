import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    course = get_package_share_directory("fpv_course")
    bringup = get_package_share_directory("ardupilot_gz_bringup")

    maze = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "iris_maze.launch.py")
        ),
        launch_arguments={
            "lidar_dim": "2",
            "use_gz_sim_gui": LaunchConfiguration("gui"),
            "rviz": "false",
        }.items(),
    )
    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[
            os.path.join(course, "config", "slam.yaml"),
            {"use_sim_time": True},
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(course, "config", "course.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("gui")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        maze,
        slam,
        rviz,
    ])
