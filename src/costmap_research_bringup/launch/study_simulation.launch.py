"""Launch the supported Nav2 TurtleBot 3 simulation as a learning baseline."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam = LaunchConfiguration("slam")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")

    nav2_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("nav2_bringup"), "launch", "tb3_simulation_launch.py"]
            )
        ),
        launch_arguments={
            "slam": slam,
            "headless": headless,
            "use_rviz": use_rviz,
            "use_sim_time": "true",
            "autostart": "true",
            "gz_version": "8",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "slam",
                default_value="True",
                description="Build a live map with SLAM Toolbox when true.",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="True",
                description="Run Gazebo without its graphical client.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="False",
                description="Open RViz when a display is available.",
            ),
            nav2_simulation,
        ]
    )
