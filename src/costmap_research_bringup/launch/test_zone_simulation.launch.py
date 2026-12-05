"""Launch the TurtleBot 3 simulation with the custom circular test-zone layer."""

import json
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


def _remove_generated_files(_context, *paths):
    for path in paths:
        try:
            os.remove(path)
        except FileNotFoundError:
            pass
    return []


def _configure_simulation(context):
    nav2_share = get_package_share_directory("nav2_bringup")
    project_share = get_package_share_directory("costmap_research_bringup")
    source_params = os.path.join(nav2_share, "params", "nav2_params.yaml")

    with open(source_params, "r", encoding="utf-8") as params_file:
        params = yaml.safe_load(params_file)

    global_params = params["global_costmap"]["global_costmap"]["ros__parameters"]
    plugins = [name for name in global_params["plugins"] if name != "test_zone_layer"]
    inflation_index = plugins.index("inflation_layer")
    plugins.insert(inflation_index, "test_zone_layer")
    global_params["plugins"] = plugins
    global_params["test_zone_layer"] = {
        "plugin": "test_zone_layer::TestZoneLayer",
        "enabled": LaunchConfiguration("zone_enabled").perform(context).lower()
        in ("true", "1", "yes"),
        "center_x": float(LaunchConfiguration("center_x").perform(context)),
        "center_y": float(LaunchConfiguration("center_y").perform(context)),
        "radius": float(LaunchConfiguration("radius").perform(context)),
        "cost": int(LaunchConfiguration("cost").perform(context)),
    }

    temp_params = tempfile.NamedTemporaryFile(
        mode="w",
        prefix="test_zone_nav2_params_",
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
    # The world includes model://mars_terrain and model://mars_rocks, and the
    # rover must spawn on the terrain surface (same as the main launch).
    model_path = os.path.join(project_share, "models")
    with open(
        os.path.join(model_path, "mars_terrain", "terrain_metadata.json"), "r", encoding="utf-8"
    ) as metadata_file:
        spawn_z = json.load(metadata_file)["spawn_z_metres"]
    gazebo_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.pathsep.join(
            path for path in (model_path, os.environ.get("GZ_SIM_RESOURCE_PATH", "")) if path),
    )

    gazebo_command = ["gz", "sim", "-r"]
    if headless:
        gazebo_command.append("-s")
    gazebo_command.append(world_path)
    gazebo = ExecuteProcess(cmd=gazebo_command, output="screen")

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
            "z_pose": f"{spawn_z:.4f}",
        }.items(),
    )

    cleanup = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                OpaqueFunction(
                    function=_remove_generated_files,
                    args=[temp_params.name],
                )
            ]
        )
    )
    return [gazebo_resource_path, gazebo, nav2_simulation, cleanup]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("slam", default_value="True"),
            DeclareLaunchArgument("headless", default_value="True"),
            DeclareLaunchArgument("use_rviz", default_value="False"),
            DeclareLaunchArgument(
                "zone_enabled",
                default_value="True",
                description="Enable the custom circular zone in the global costmap.",
            ),
            DeclareLaunchArgument("center_x", default_value="1.0"),
            DeclareLaunchArgument("center_y", default_value="0.5"),
            DeclareLaunchArgument("radius", default_value="0.5"),
            DeclareLaunchArgument(
                "cost",
                default_value="254",
                description="Cost written inside the zone (0-254; 254 is lethal).",
            ),
            OpaqueFunction(function=_configure_simulation),
        ]
    )
