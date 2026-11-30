"""Launch the TurtleBot 3 simulation with the evidence-weighted terrain-risk layer."""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _remove_generated_files(_context, *paths):
    for path in paths:
        try:
            os.remove(path)
        except FileNotFoundError:
            pass
    return []


def _float_argument(context, name):
    return float(LaunchConfiguration(name).perform(context))


def _configure_simulation(context):
    nav2_share = get_package_share_directory("nav2_bringup")
    project_share = get_package_share_directory("costmap_research_bringup")
    source_params = os.path.join(nav2_share, "params", "nav2_params.yaml")

    with open(source_params, "r", encoding="utf-8") as params_file:
        params = yaml.safe_load(params_file)

    global_params = params["global_costmap"]["global_costmap"]["ros__parameters"]
    params["local_costmap"]["local_costmap"]["ros__parameters"][
        "initial_transform_timeout"
    ] = 10.0
    global_params["initial_transform_timeout"] = 10.0
    plugins = [name for name in global_params["plugins"] if name != "terrain_risk_layer"]
    inflation_index = plugins.index("inflation_layer")
    plugins.insert(inflation_index, "terrain_risk_layer")
    global_params["plugins"] = plugins
    global_params["terrain_risk_layer"] = {
        "plugin": "test_zone_layer::TerrainRiskLayer",
        "enabled": LaunchConfiguration("risk_enabled").perform(context).lower()
        in ("true", "1", "yes"),
        "input_mode": LaunchConfiguration("terrain_source").perform(context),
        "risk_grid_topic": LaunchConfiguration("risk_grid_topic").perform(context),
        "grid_timeout_seconds": _float_argument(context, "grid_timeout_seconds"),
        "center_x": _float_argument(context, "center_x"),
        "center_y": _float_argument(context, "center_y"),
        "radius": _float_argument(context, "radius"),
        "slope_degrees": _float_argument(context, "slope_degrees"),
        "slope_limit_degrees": _float_argument(context, "slope_limit_degrees"),
        "roughness": _float_argument(context, "roughness"),
        "roughness_limit": _float_argument(context, "roughness_limit"),
        "step_height": _float_argument(context, "step_height"),
        "step_limit": _float_argument(context, "step_limit"),
        "confidence": _float_argument(context, "confidence"),
        "slope_weight": _float_argument(context, "slope_weight"),
        "roughness_weight": _float_argument(context, "roughness_weight"),
        "step_weight": _float_argument(context, "step_weight"),
        "uncertainty_weight": _float_argument(context, "uncertainty_weight"),
        "lethal_threshold": _float_argument(context, "lethal_threshold"),
    }

    temp_params = tempfile.NamedTemporaryFile(
        mode="w",
        prefix="terrain_risk_nav2_params_",
        suffix=".yaml",
        delete=False,
        encoding="utf-8",
    )
    with temp_params:
        yaml.safe_dump(params, temp_params, sort_keys=False)

    headless = LaunchConfiguration("headless").perform(context).lower() in (
        "true",
        "1",
        "yes",
    )
    world_path = os.path.join(project_share, "worlds", "test_zone_world.sdf")
    model_path = os.path.join(project_share, "models")
    existing_resource_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    resource_path = os.pathsep.join(
        path for path in (model_path, existing_resource_path) if path
    )
    gazebo_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", resource_path
    )

    gazebo_command = ["gz", "sim", "-r"]
    if headless:
        gazebo_command.append("-s")
    gazebo_command.append(world_path)
    gazebo = ExecuteProcess(cmd=gazebo_command, output="screen")

    gazebo_points_topic = (
        "/world/default/model/turtlebot3_waffle/link/camera_link/sensor/"
        "intel_realsense_r200_depth/depth_image/points"
    )
    depth_points_topic = LaunchConfiguration("depth_points_topic").perform(context)
    depth_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="terrain_depth_bridge",
        arguments=[
            gazebo_points_topic
            + "@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked"
        ],
        remappings=[(gazebo_points_topic, depth_points_topic)],
        output="screen",
    )

    terrain_mapper = Node(
        package="test_zone_layer",
        executable="terrain_elevation_mapper",
        name="terrain_elevation_mapper",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "input_topic": depth_points_topic,
                "sensor_frame_override": LaunchConfiguration(
                    "sensor_frame_override"
                ).perform(context),
                "risk_topic": LaunchConfiguration("risk_grid_topic").perform(context),
                "resolution": _float_argument(context, "terrain_resolution"),
                "width_cells": int(LaunchConfiguration("terrain_width_cells").perform(context)),
                "height_cells": int(LaunchConfiguration("terrain_height_cells").perform(context)),
                "point_stride": int(LaunchConfiguration("point_stride").perform(context)),
                "observation_decay_seconds": _float_argument(
                    context, "observation_decay_seconds"
                ),
                "stale_timeout_seconds": _float_argument(
                    context, "stale_timeout_seconds"
                ),
                "slope_limit_degrees": _float_argument(context, "slope_limit_degrees"),
                "roughness_limit": _float_argument(context, "roughness_limit"),
                "step_limit": _float_argument(context, "step_limit"),
                "slope_weight": _float_argument(context, "slope_weight"),
                "roughness_weight": _float_argument(context, "roughness_weight"),
                "step_weight": _float_argument(context, "step_weight"),
                "uncertainty_weight": _float_argument(context, "uncertainty_weight"),
            }
        ],
    )

    nav2_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "tb3_simulation_launch.py")
        ),
        launch_arguments={
            "params_file": temp_params.name,
            "slam": LaunchConfiguration("slam"),
            "headless": LaunchConfiguration("headless"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "use_simulator": "False",
            "world": world_path,
            "use_sim_time": "true",
            "autostart": "true",
            "gz_version": "8",
            "x_pose": "0.0",
            "y_pose": "0.0",
            "z_pose": "0.12",
        }.items(),
    )

    cleanup = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                OpaqueFunction(function=_remove_generated_files, args=[temp_params.name])
            ]
        )
    )
    return [
        gazebo_resource_path,
        gazebo,
        depth_bridge,
        terrain_mapper,
        nav2_simulation,
        cleanup,
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("slam", default_value="True"),
        DeclareLaunchArgument("headless", default_value="True"),
        DeclareLaunchArgument("use_rviz", default_value="False"),
        DeclareLaunchArgument("risk_enabled", default_value="True"),
        DeclareLaunchArgument("terrain_source", default_value="grid"),
        DeclareLaunchArgument("depth_points_topic", default_value="/terrain/depth/points"),
        DeclareLaunchArgument("sensor_frame_override", default_value="camera_link"),
        DeclareLaunchArgument("risk_grid_topic", default_value="/terrain/risk_grid"),
        DeclareLaunchArgument("grid_timeout_seconds", default_value="2.0"),
        DeclareLaunchArgument("terrain_resolution", default_value="0.10"),
        DeclareLaunchArgument("terrain_width_cells", default_value="80"),
        DeclareLaunchArgument("terrain_height_cells", default_value="60"),
        DeclareLaunchArgument("point_stride", default_value="8"),
        DeclareLaunchArgument("observation_decay_seconds", default_value="5.0"),
        DeclareLaunchArgument("stale_timeout_seconds", default_value="15.0"),
        DeclareLaunchArgument("center_x", default_value="1.0"),
        DeclareLaunchArgument("center_y", default_value="0.5"),
        DeclareLaunchArgument("radius", default_value="0.75"),
        DeclareLaunchArgument("slope_degrees", default_value="28.0"),
        DeclareLaunchArgument("slope_limit_degrees", default_value="30.0"),
        DeclareLaunchArgument("roughness", default_value="0.16"),
        DeclareLaunchArgument("roughness_limit", default_value="0.20"),
        DeclareLaunchArgument("step_height", default_value="0.16"),
        DeclareLaunchArgument("step_limit", default_value="0.20"),
        DeclareLaunchArgument("confidence", default_value="0.20"),
        DeclareLaunchArgument("slope_weight", default_value="0.45"),
        DeclareLaunchArgument("roughness_weight", default_value="0.35"),
        DeclareLaunchArgument("step_weight", default_value="0.20"),
        DeclareLaunchArgument("uncertainty_weight", default_value="0.25"),
        DeclareLaunchArgument("lethal_threshold", default_value="0.90"),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_configure_simulation)])
