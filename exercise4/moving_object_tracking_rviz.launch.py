from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("exercise4_perception"))
    return LaunchDescription([
        DeclareLaunchArgument("bag_path", description="Path to moving-object ROS 2 bag"),
        DeclareLaunchArgument("algorithm_module", default_value="workspace.scan_algorithms"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=str(share / "config" / "moving_object_tracking.rviz"),
            description="RViz configuration file for moving object tracking",
        ),
        DeclareLaunchArgument("play_bag", default_value="true"),
        DeclareLaunchArgument("rate", default_value="1.0"),
        DeclareLaunchArgument("track_distance", default_value="0.25"),
        DeclareLaunchArgument("min_area", default_value="300"),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="camera_optical_frame_tf",
            arguments=["0", "0", "0", "0", "0", "0", "map", "camera_color_optical_frame"],
        ),
        ExecuteProcess(
            cmd=[
                "ros2", "bag", "play", LaunchConfiguration("bag_path"),
                "--rate", LaunchConfiguration("rate"),
                "--loop",
            ],
            condition=IfCondition(LaunchConfiguration("play_bag")),
            output="screen",
        ),
        Node(
            package="exercise4_perception",
            executable="moving_object_tracker",
            name="moving_object_tracker",
            output="screen",
            parameters=[{
                "algorithm_module": LaunchConfiguration("algorithm_module"),
                "track_distance": LaunchConfiguration("track_distance"),
                "min_area": LaunchConfiguration("min_area"),
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_moving_object",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
