"""Launch the TurtleBot 3 simulation with the evidence-weighted terrain-risk layer."""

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
    tb3_sim_share = get_package_share_directory("nav2_minimal_tb3_sim")
    project_share = get_package_share_directory("costmap_research_bringup")
    source_params = os.path.join(nav2_share, "params", "nav2_params.yaml")

    with open(source_params, "r", encoding="utf-8") as params_file:
        params = yaml.safe_load(params_file)

    global_params = params["global_costmap"]["global_costmap"]["ros__parameters"]
    # SLAM publishes map only after its first processed scan; on a loaded
    # machine that took over 10 s and Nav2 aborted bringup (5 Dec).
    params["local_costmap"]["local_costmap"]["ros__parameters"][
        "initial_transform_timeout"
    ] = 30.0
    global_params["initial_transform_timeout"] = 30.0
    local_params = params["local_costmap"]["local_costmap"]["ros__parameters"]
    terrain_layer = {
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

    # On rough ground a planar lidar mostly measures the ground itself, so by
    # default both costmaps use the depth-camera terrain layer only (as Mars
    # rover autonomy uses stereo height maps). lidar_obstacles:=True restores
    # the stock SLAM static layer and lidar obstacle/voxel layers.
    lidar_obstacles = LaunchConfiguration("lidar_obstacles").perform(context).lower() in (
        "true", "1", "yes",
    )
    if lidar_obstacles:
        global_plugins = [
            name for name in global_params["plugins"] if name != "inflation_layer"
        ] + ["terrain_risk_layer", "inflation_layer"]
        local_plugins = [
            name for name in local_params["plugins"] if name != "inflation_layer"
        ] + ["terrain_risk_layer", "inflation_layer"]
    else:
        global_plugins = ["terrain_risk_layer", "inflation_layer"]
        local_plugins = ["terrain_risk_layer", "inflation_layer"]
        # Without a static layer the global costmap needs an explicit extent
        # covering the 18 m world.
        global_params.update({"width": 20, "height": 20, "origin_x": -10.0, "origin_y": -10.0})
    global_params["plugins"] = global_plugins
    local_params["plugins"] = local_plugins
    global_params["terrain_risk_layer"] = dict(terrain_layer)
    local_params["terrain_risk_layer"] = dict(terrain_layer)
    # Cost for unobserved cells inside the terrain window (-1 = off). NavFn
    # already gives unknown cells its highest passable cost (253) in the
    # global costmap; the local costmap does not track unknown space, so
    # without this the controller treats unseen ground as free.
    global_params["terrain_risk_layer"]["unknown_cost"] = int(
        LaunchConfiguration("unknown_cost_global").perform(context))
    local_params["terrain_risk_layer"]["unknown_cost"] = int(
        LaunchConfiguration("unknown_cost_local").perform(context))

    # Lidar ground-return filtering: costmaps and SLAM read the filtered scan.
    scan_filter = LaunchConfiguration("scan_filter").perform(context).lower() in (
        "true", "1", "yes",
    )
    scan_topic = "/scan_filtered" if scan_filter else "/scan"
    params["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]["scan"][
        "topic"
    ] = scan_topic
    params["local_costmap"]["local_costmap"]["ros__parameters"]["voxel_layer"]["scan"][
        "topic"
    ] = scan_topic
    with open(
        os.path.join(
            get_package_share_directory("slam_toolbox"), "config",
            "mapper_params_online_sync.yaml",
        ),
        "r",
        encoding="utf-8",
    ) as slam_file:
        slam_params = yaml.safe_load(slam_file)
    # Phase 4 SLAM input chain: scan_topic -> [scan_degrader] -> [adaptive
    # scan gate] -> SLAM Toolbox. slam_scan_mode "direct" (default) feeds SLAM
    # the filtered scan as before.
    slam_input_nodes = []
    slam_scan_topic = scan_topic
    episodes = LaunchConfiguration("scan_degradation").perform(context)
    if episodes:
        slam_input_nodes.append(Node(
            package="costmap_research_bringup", executable="scan_degrader.py",
            name="scan_degrader", output="screen",
            parameters=[{
                "use_sim_time": True, "input_topic": slam_scan_topic,
                "output_topic": "/scan_degraded", "episodes": episodes,
                "noise_std": _float_argument(context, "degrade_noise"),
                "dropout": _float_argument(context, "degrade_dropout"),
                "max_range": _float_argument(context, "degrade_max_range"),
            }],
        ))
        slam_scan_topic = "/scan_degraded"
    slam_scan_mode = LaunchConfiguration("slam_scan_mode").perform(context)
    if slam_scan_mode != "direct":
        slam_input_nodes.append(Node(
            package="costmap_research_bringup", executable="adaptive_scan_gate.py",
            name="adaptive_scan_gate", output="screen",
            parameters=[{
                "use_sim_time": True, "input_topic": slam_scan_topic,
                "output_topic": "/scan_slam", "mode": slam_scan_mode,
            }],
        ))
        slam_scan_topic = "/scan_slam"
    slam_params["slam_toolbox"]["ros__parameters"]["scan_topic"] = slam_scan_topic
    # SLAM Toolbox stamps map->odom at (last scan + transform_timeout). With
    # the 5 Hz lidar the stock 0.2 s covers exactly one scan period, so any
    # scan latency leaves map->odom in the past and Nav2 aborts goals with
    # "extrapolation into the future" (AMCL future-dates by 1.0 s by default).
    slam_params["slam_toolbox"]["ros__parameters"]["transform_timeout"] = _float_argument(
        context, "slam_transform_timeout"
    )
    # SLAM Toolbox overrides: a YAML file with slam_toolbox: ros__parameters:
    # {...}, merged over the stock values. Default: config/
    # slam_toolbox_terrain.yaml; "stock" uses the unmodified parameters.
    slam_overrides = LaunchConfiguration("slam_params_file").perform(context)
    if slam_overrides == "default":
        slam_overrides = os.path.join(project_share, "config", "slam_toolbox_terrain.yaml")
    if slam_overrides and slam_overrides != "stock":
        with open(slam_overrides, "r", encoding="utf-8") as override_file:
            override = yaml.safe_load(override_file) or {}
        slam_params["slam_toolbox"]["ros__parameters"].update(
            override.get("slam_toolbox", {}).get("ros__parameters", {})
        )
    params["slam_toolbox"] = slam_params["slam_toolbox"]

    # Reversing drives the forward-facing depth camera's blind side onto
    # ground it never saw (79 % of never-seen driven cells, 5 Dec). Limit
    # MPPI reverse speed and the backup recovery distance.
    params["controller_server"]["ros__parameters"]["FollowPath"]["vx_min"] = -abs(
        _float_argument(context, "max_reverse_speed"))
    stock_bt = os.path.join(
        get_package_share_directory("nav2_bt_navigator"), "behavior_trees",
        "navigate_to_pose_w_replanning_and_recovery.xml")
    with open(stock_bt, "r", encoding="utf-8") as bt_file:
        bt_text = bt_file.read()
    backup_dist = _float_argument(context, "backup_dist")
    if 'backup_dist="0.30"' not in bt_text:
        raise RuntimeError("Stock behaviour tree changed: backup_dist not found")
    bt_text = bt_text.replace('backup_dist="0.30"', f'backup_dist="{backup_dist:.2f}"')
    temp_bt = tempfile.NamedTemporaryFile(
        mode="w", prefix="terrain_nav_to_pose_", suffix=".xml", delete=False,
        encoding="utf-8")
    with temp_bt:
        temp_bt.write(bt_text)
    params["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = temp_bt.name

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
    # world_dir: a world written by tools/generate_mars_terrain.py
    # --output-dir (world.sdf + models/); empty = the packaged default world.
    world_dir = LaunchConfiguration("world_dir").perform(context)
    if world_dir:
        world_dir = os.path.abspath(os.path.expanduser(world_dir))
        world_path = os.path.join(world_dir, "world.sdf")
        model_path = os.path.join(world_dir, "models")
        if not os.path.isfile(world_path):
            raise RuntimeError(f"world_dir has no world.sdf: {world_dir}")
    else:
        world_path = os.path.join(project_share, "worlds", "test_zone_world.sdf")
        model_path = os.path.join(project_share, "models")
    with open(
        os.path.join(model_path, "mars_terrain", "terrain_metadata.json"), "r", encoding="utf-8"
    ) as metadata_file:
        spawn_z = json.load(metadata_file)["spawn_z_metres"]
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

    # Simulator ground truth (true 3-D world pose of the robot), published by an
    # OdometryPublisher added to the robot model below. It stays off /tf so it
    # is only used for evaluation (slip, odometry and SLAM trajectory error).
    ground_truth_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ground_truth_bridge",
        arguments=["/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"],
        parameters=[{"use_sim_time": True}],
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
                "global_frame": LaunchConfiguration("terrain_frame").perform(context),
                "input_topic": depth_points_topic,
                "sensor_frame_override": LaunchConfiguration(
                    "sensor_frame_override"
                ).perform(context),
                "risk_topic": LaunchConfiguration("risk_grid_topic").perform(context),
                "resolution": _float_argument(context, "terrain_resolution"),
                "width_cells": int(LaunchConfiguration("terrain_width_cells").perform(context)),
                "height_cells": int(LaunchConfiguration("terrain_height_cells").perform(context)),
                "point_stride": int(LaunchConfiguration("point_stride").perform(context)),
                "min_elevation": _float_argument(context, "min_elevation"),
                "max_elevation": _float_argument(context, "max_elevation"),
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
                "lethal_threshold": _float_argument(context, "lethal_threshold"),
                "lethal_slope_degrees": _float_argument(context, "lethal_slope_degrees"),
                "lethal_step_height": _float_argument(context, "lethal_step_height"),
                "lethal_step_min_samples": int(
                    LaunchConfiguration("lethal_step_min_samples").perform(context)),
                "max_sensor_range": _float_argument(context, "max_sensor_range"),
            }
        ],
    )

    # Odometry source. "imu_ekf" replaces the DiffDrive plugin's planar
    # odom -> base_footprint transform with a 3-D EKF (wheel velocity + IMU
    # attitude), so the depth camera is placed at the correct height and tilt.
    odometry_source = LaunchConfiguration("odometry_source").perform(context)
    if odometry_source not in ("imu_ekf", "wheel"):
        raise ValueError("odometry_source must be 'imu_ekf' or 'wheel'")
    generated_files = [temp_params.name, temp_bt.name]
    with open(
        os.path.join(tb3_sim_share, "urdf", "gz_waffle.sdf.xacro"), "r", encoding="utf-8"
    ) as robot_file:
        robot_text = robot_file.read()
    ground_truth_plugin = """
    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>ground_truth_base</robot_base_frame>
      <odom_topic>/ground_truth/odom</odom_topic>
      <tf_topic>/ground_truth/tf_unused</tf_topic>
      <dimensions>3</dimensions>
      <odom_publish_frequency>50</odom_publish_frequency>
    </plugin>
  </model>"""
    if robot_text.count("</model>") != 1:
        raise RuntimeError("Expected exactly one </model> in the TurtleBot SDF")
    robot_text = robot_text.replace("</model>", ground_truth_plugin, 1)
    # nav2_minimal_tb3_sim's SDF declares imu_link without a joint, so the IMU
    # is a separate free-falling body: it reports identity orientation, ~0
    # angular rate and ~0 acceleration. Attach it as the URDF does
    # (base_link + 0.068 m, base_link = base_footprint + 0.010 m) with a
    # negligible mass so it does not change the robot's dynamics.
    imu_link = '<link name="imu_link">'
    if robot_text.count(imu_link) != 1 or "imu_joint" in robot_text:
        raise RuntimeError("Unexpected imu_link definition in the TurtleBot SDF")
    robot_text = robot_text.replace(
        imu_link,
        imu_link
        + """
        <pose>0 0 0.078 0 0 0</pose>
        <inertial>
          <mass>0.001</mass>
          <inertia>
            <ixx>1e-7</ixx><iyy>1e-7</iyy><izz>1e-7</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>""",
        1,
    )
    robot_text = robot_text.replace(
        "  </model>",
        """    <joint name="imu_joint" type="fixed">
      <parent>base_link</parent>
      <child>imu_link</child>
    </joint>
  </model>""",
        1,
    )
    # The stock wheels use force-dependent lateral slip (slip1 = 0.035 along
    # the axle), which makes the robot creep sideways down any slope.
    stock_slip = "<slip1>0.035</slip1>"
    if robot_text.count(stock_slip) != 2:
        raise RuntimeError("Expected two wheel slip1 entries in the TurtleBot SDF")
    robot_text = robot_text.replace(
        stock_slip,
        f"<slip1>{_float_argument(context, 'wheel_lateral_slip')}</slip1>",
    )
    odometry_nodes = []
    if odometry_source == "imu_ekf":
        wheel_tf = "<tf_topic>$(arg namespace)/tf</tf_topic>"
        if wheel_tf not in robot_text:
            raise RuntimeError("Could not find the DiffDrive tf_topic in the TurtleBot SDF")
        robot_text = robot_text.replace(
            wheel_tf, "<tf_topic>$(arg namespace)/wheel_odom_tf</tf_topic>"
        )
        odometry_nodes.append(
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[
                    os.path.join(project_share, "config", "ekf_3d_odometry.yaml"),
                    {"use_sim_time": True},
                ],
            )
        )

    if scan_filter:
        odometry_nodes.append(
            Node(
                package="costmap_research_bringup",
                executable="terrain_scan_filter.py",
                name="terrain_scan_filter",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "map_frame": LaunchConfiguration("terrain_frame").perform(context),
                        "resolution": _float_argument(context, "terrain_resolution"),
                        "ground_tolerance": _float_argument(context, "ground_tolerance"),
                    }
                ],
            )
        )

    # Recovers bringups where a lost lifecycle reply leaves SLAM inactive or
    # Nav2 unstarted (2 of 7 headless runs on 5 Dec).
    watchdog = []
    if LaunchConfiguration("slam").perform(context).lower() in ("true", "1", "yes"):
        watchdog.append(
            Node(
                package="costmap_research_bringup",
                executable="bringup_watchdog.py",
                name="bringup_watchdog",
                output="screen",
            )
        )

    robot_override = tempfile.NamedTemporaryFile(
        mode="w", prefix="tb3_waffle_", suffix=".sdf.xacro", delete=False, encoding="utf-8"
    )
    with robot_override:
        robot_override.write(robot_text)
    robot_sdf = robot_override.name
    generated_files.append(robot_sdf)

    nav2_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "tb3_simulation_launch.py")
        ),
        launch_arguments={
            "robot_sdf": robot_sdf,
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
            "z_pose": f"{spawn_z:.4f}",
        }.items(),
    )

    cleanup = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                OpaqueFunction(function=_remove_generated_files, args=generated_files)
            ]
        )
    )
    return [
        gazebo_resource_path,
        gazebo,
        depth_bridge,
        ground_truth_bridge,
        terrain_mapper,
        *odometry_nodes,
        nav2_simulation,
        *watchdog,
        *slam_input_nodes,
        cleanup,
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("slam", default_value="True"),
        DeclareLaunchArgument("headless", default_value="True"),
        DeclareLaunchArgument("use_rviz", default_value="False"),
        DeclareLaunchArgument("risk_enabled", default_value="True"),
        DeclareLaunchArgument("odometry_source", default_value="imu_ekf"),
        DeclareLaunchArgument("scan_filter", default_value="True"),
        DeclareLaunchArgument("lidar_obstacles", default_value="False"),
        DeclareLaunchArgument("wheel_lateral_slip", default_value="0.0"),
        # Measured TurtleBot 3 Waffle limits on mu = 0.82 ground: climbs 10 deg,
        # fails 15 deg (chassis approach angle about 11 deg); mounts a 1 cm
        # step, fails 2 cm. Residual range sees about 45 % of a sharp step, so
        # 0.03 m corresponds to about a 6.7 cm edge (the 1.5 cm limit is below
        # what 0.10 m depth cells resolve reliably). On sparse cells (< 100
        # depth samples) the step residual is mostly noise: 91 % of clearly
        # false lethal cells came from it, so the step limit needs 100 samples
        # (5 Dec: false lethal on safe ground 9.1 % -> about 5 %, recall kept).
        DeclareLaunchArgument("lethal_slope_degrees", default_value="11.0"),
        DeclareLaunchArgument("lethal_step_height", default_value="0.03"),
        DeclareLaunchArgument("lethal_step_min_samples", default_value="100"),
        DeclareLaunchArgument("max_sensor_range", default_value="5.0"),
        DeclareLaunchArgument("ground_tolerance", default_value="0.07"),
        DeclareLaunchArgument("terrain_source", default_value="grid"),
        # Frame the elevation memory is stored in. "map" follows SLAM Toolbox,
        # so every map->odom correction shifts new depth points against old
        # ones and creates false steps; "odom" (3-D EKF) is continuous and
        # only drifts slowly over the 15 s memory.
        DeclareLaunchArgument("terrain_frame", default_value="odom"),
        DeclareLaunchArgument("slam_transform_timeout", default_value="0.5"),
        DeclareLaunchArgument("slam_params_file", default_value="default"),
        DeclareLaunchArgument("unknown_cost_local", default_value="-1"),
        # 5 Dec: reverse 0.05 m/s and backup 0.10 m cut never-seen driven
        # cells 27-33 % -> 9 % and gave 8/8 goals (stock 0.35 / 0.30: 7/8).
        DeclareLaunchArgument("max_reverse_speed", default_value="0.05"),
        DeclareLaunchArgument("world_dir", default_value=""),
        # Phase 4: degradation episodes "start:end,..." (s since first scan).
        DeclareLaunchArgument("scan_degradation", default_value=""),
        DeclareLaunchArgument("degrade_noise", default_value="0.05"),
        DeclareLaunchArgument("degrade_dropout", default_value="0.3"),
        DeclareLaunchArgument("degrade_max_range", default_value="0.0"),
        # direct | adaptive | open | closed (see adaptive_scan_gate.py).
        DeclareLaunchArgument("slam_scan_mode", default_value="direct"),
        DeclareLaunchArgument("backup_dist", default_value="0.10"),
        DeclareLaunchArgument("unknown_cost_global", default_value="-1"),
        DeclareLaunchArgument("depth_points_topic", default_value="/terrain/depth/points"),
        DeclareLaunchArgument("sensor_frame_override", default_value="camera_link"),
        DeclareLaunchArgument("risk_grid_topic", default_value="/terrain/risk_grid"),
        DeclareLaunchArgument("grid_timeout_seconds", default_value="2.0"),
        DeclareLaunchArgument("terrain_resolution", default_value="0.10"),
        DeclareLaunchArgument("terrain_width_cells", default_value="80"),
        DeclareLaunchArgument("terrain_height_cells", default_value="60"),
        DeclareLaunchArgument("point_stride", default_value="8"),
        # Map-frame height window; the Mars world spans about -0.30 to +0.53 m
        # relative to the spawn ground, so the window must include crater floors.
        DeclareLaunchArgument("min_elevation", default_value="-0.60"),
        DeclareLaunchArgument("max_elevation", default_value="0.80"),
        DeclareLaunchArgument("observation_decay_seconds", default_value="5.0"),
        DeclareLaunchArgument("stale_timeout_seconds", default_value="15.0"),
        DeclareLaunchArgument("center_x", default_value="1.0"),
        DeclareLaunchArgument("center_y", default_value="0.5"),
        DeclareLaunchArgument("radius", default_value="0.75"),
        DeclareLaunchArgument("slope_degrees", default_value="28.0"),
        DeclareLaunchArgument("slope_limit_degrees", default_value="11.0"),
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
