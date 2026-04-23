from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    task_stage = LaunchConfiguration("task_stage")
    show_debug_windows = LaunchConfiguration("show_debug_windows")
    visualize_open3d = LaunchConfiguration("visualize_open3d")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("detection"), "config", "detect_cube_params.yaml"]
                ),
                description="Path to the parameter file for cube detection.",
            ),
            DeclareLaunchArgument(
                "task_stage",
                default_value="5",
                description="Experiment task stage to run, valid values are 1 to 5.",
            ),
            DeclareLaunchArgument(
                "show_debug_windows",
                default_value="true",
                description="Whether to open OpenCV debug windows.",
            ),
            DeclareLaunchArgument(
                "visualize_open3d",
                default_value="true",
                description="Whether to open the Open3D point-cloud window for Task3-Task5.",
            ),
            Node(
                package="detection",
                executable="detect_cube.py",
                name="cube_detector",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "task_stage": task_stage,
                        "show_debug_windows": show_debug_windows,
                        "visualize_open3d": visualize_open3d,
                    },
                ],
            ),
        ]
    )
