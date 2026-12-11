#!/usr/bin/env python3

import math
import os
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from nav2_common.launch import ReplaceString, RewrittenYaml


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _experimental_model(model_path, high_rate_imu, drive_gain, force_limit):
    """Create an opt-in model without modifying the original SDF."""
    tree = ET.parse(model_path)
    if high_rate_imu:
        sensors = tree.findall(".//link[@name='sim_lidar']/sensor[@name='sim_imu']")
        if len(sensors) != 1 or sensors[0].get("type") != "imu":
            raise RuntimeError("integrated IMU requires exactly one sim_lidar/sim_imu sensor")
        sensor = sensors[0]
        if sensor.findtext("topic") != "/sim/imu" or sensor.find("update_rate") is None:
            raise RuntimeError("integrated IMU requires the /sim/imu topic and an update rate")
        sensor.find("update_rate").text = "1000"
    if drive_gain is not None or force_limit is not None:
        plugins = tree.findall(".//plugin[@name='ignition::gazebo::systems::MecanumDrive2']")
        if len(plugins) != 1:
            raise RuntimeError("x drive overrides require exactly one MecanumDrive2 plugin")
        for name, value in (("x_drive_gain", drive_gain), ("x_drive_force_limit", force_limit)):
            if value is not None:
                element = plugins[0].find(name)
                if element is None:
                    element = ET.SubElement(plugins[0], name)
                element.text = str(value)
    with tempfile.NamedTemporaryFile(prefix="sentry-imu-", suffix=".sdf", delete=False) as model:
        try:
            tree.write(model, encoding="utf-8", xml_declaration=True)
        except Exception:
            os.unlink(model.name)
            raise
        return model.name


def _launch_setup(context, package_share):
    world_name = LaunchConfiguration("world").perform(context)
    chassis_type = LaunchConfiguration("chassis_type").perform(context)
    headless = _as_bool(LaunchConfiguration("headless").perform(context))
    use_icp = _as_bool(LaunchConfiguration("use_icp").perform(context))
    gicp_continuous = _as_bool(LaunchConfiguration("gicp_continuous").perform(context))
    gicp_results_path = LaunchConfiguration("gicp_results_path").perform(context)
    spawn_overrides = {
        key: LaunchConfiguration(f"spawn_{key}").perform(context)
        for key in ("x", "y", "z", "yaw")
    }

    if chassis_type not in ("omni", "diff"):
        raise RuntimeError("chassis_type must be 'omni' or 'diff'")

    worlds_config_path = os.path.join(package_share, "config", "worlds.yaml")
    with open(worlds_config_path, encoding="utf-8") as stream:
        worlds = yaml.safe_load(stream)
    if world_name not in worlds:
        raise RuntimeError(
            f"unknown world '{world_name}', choose one of: {', '.join(sorted(worlds))}"
        )

    world_config = worlds[world_name]
    spawn = world_config["spawn"]
    world_path = os.path.join(package_share, world_config["world"])
    map_path = os.path.join(package_share, world_config["map"])
    model_path = LaunchConfiguration("vehicle_model_path").perform(context) or os.path.join(
        package_share, "resource", "models", f"sentry_{chassis_type}", "model.sdf"
    )
    integrated_imu = _as_bool(LaunchConfiguration("integrated_imu", default="false").perform(context))
    integrated_planar_limit = 4.0
    if integrated_imu:
        integrated_planar_limit = float(
            LaunchConfiguration("integrated_imu_planar_limit").perform(context)
        )
        if not math.isfinite(integrated_planar_limit) or integrated_planar_limit <= 0.0:
            raise RuntimeError("integrated_imu_planar_limit must be finite and positive")
    drive_overrides = []
    for key in ("x_drive_gain", "x_drive_force_limit"):
        value = LaunchConfiguration(key, default="").perform(context)
        number = float(value) if value else None
        if number is not None and (not math.isfinite(number) or number <= 0.0):
            raise RuntimeError(f"{key} must be finite and positive")
        drive_overrides.append(number)
    temporary_model = (
        _experimental_model(model_path, integrated_imu, *drive_overrides)
        if integrated_imu or any(value is not None for value in drive_overrides) else None
    )
    if temporary_model:
        model_path = temporary_model
    bridge_path = os.path.join(package_share, "config", "ros_gz_bridge.yaml")
    point_lio_path = os.path.join(package_share, "config", "point_lio_sim.yaml")
    gicp_path = os.path.join(package_share, "config", "gicp_sim.yaml")
    mid360_pattern_path = os.path.join(
        package_share,
        "resource",
        "models",
        "mid360",
        "scan_mode",
        "mid360-real-centr-lowprofile.csv",
    )
    nav2_params_path = os.environ.get("GROUND_BENCH_NAV2_PARAMS", os.path.join(package_share, "config", "nav2_sim.yaml"))
    nav2_param_rewrites = {}
    tunnel_mask_config = world_config.get("tunnel_mask", {})
    if tunnel_mask_config:
        tunnel_yaml = os.path.join(package_share, tunnel_mask_config["yaml"])
        tunnel_pgm = os.path.join(package_share, tunnel_mask_config["pgm"])
        if not os.path.isfile(tunnel_yaml) or not os.path.isfile(tunnel_pgm):
            raise RuntimeError(f"tunnel mask is incomplete for world '{world_name}'")
        nav2_param_rewrites = {
            "planner_server.ros__parameters.MincoPlanner.priormap.tunnel_mask.enable": "true",
            "planner_server.ros__parameters.MincoPlanner.priormap.tunnel_mask.yaml_path": tunnel_yaml,
            "planner_server.ros__parameters.MincoPlanner.priormap.tunnel_mask.pgm_path": tunnel_pgm,
        }
    configured_nav2_params = RewrittenYaml(
        source_file=ReplaceString(
            source_file=nav2_params_path,
            replacements={"<simulation_share>": package_share},
        ),
        param_rewrites=nav2_param_rewrites,
        convert_types=True,
    )

    point_lio_overrides = {
        "runtime_pos_log_enable": _as_bool(
            LaunchConfiguration("point_lio_runtime_log").perform(context)
        ),
        "runtime_log_path": LaunchConfiguration("point_lio_runtime_log_path").perform(context),
        "mapping.imu_en": _as_bool(LaunchConfiguration("point_lio_imu_en").perform(context)),
        "base_link_tf_real_yaw": _as_bool(
            LaunchConfiguration("point_lio_base_link_real_yaw").perform(context)
        ),
    }
    icp_cfg = world_config.get("icp", {})
    if use_icp and bool(icp_cfg.get("enable", False)):
        hot_restart_pcd = os.path.join(package_share, icp_cfg["target_pcd"])
        if os.path.isfile(hot_restart_pcd):
            point_lio_overrides.update({
                "hot_restart.enable": False,
                "hot_restart.map_frame": "pcd_map",
                "hot_restart.prior_pcd_map_path": hot_restart_pcd,
            })

    x = float(spawn_overrides["x"] or spawn["x"])
    y = float(spawn_overrides["y"] or spawn["y"])
    z = float(spawn_overrides["z"] or spawn["z"])
    yaw = float(spawn_overrides["yaw"] or spawn["yaw"])
    fusion_x = x + 0.2 * math.sin(yaw)
    fusion_y = y - 0.2 * math.cos(yaw)

    gz_args = f"-r {'-s ' if headless else ''}{world_path}"
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={"gz_version": "6", "gz_args": gz_args}.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_sentry",
        output="screen",
        arguments=[
            "-file", model_path, "-name", "sentry",
            "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw),
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="simulation_bridge",
        output="screen",
        parameters=[{"config_file": bridge_path, "use_sim_time": True}],
    )

    imu_parameters = {
        "use_sim_time": True,
        "input_topic": "/sim/imu_raw",
        "output_topic": "/ground_benchmark/unused_physics_imu",
        "acceleration_limit": 29.43,
        "angular_velocity_limit": 35.0,
        "dynamic_acceleration_limit": 4.0,
        "vertical_dynamic_acceleration_limit": LaunchConfiguration(
            "vertical_dynamic_acceleration_limit"
        ),
    }
    if integrated_imu:
        imu_parameters["dynamic_acceleration_limit"] = integrated_planar_limit
    imu_filter = Node(
        package="sentry_simulation",
        executable="sentry_sim_imu_filter" if not integrated_imu else "sentry_sim_imu_integrated_filter",
        name="sentry_sim_imu_filter",
        output="screen",
        parameters=[imu_parameters],
    )

    point_lio_container = ComposableNodeContainer(
        name="livox_pointlio_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        composable_node_descriptions=[
            ComposableNode(
                package="sentry_simulation",
                plugin="sentry_simulation::PointCloudAdapter",
                name="pointcloud_adapter",
                parameters=[{
                    "use_sim_time": True,
                    "left_front_input_topic": "/sim/lidar/left/front/points",
                    "left_rear_input_topic": "/sim/lidar/left/rear/points",
                    "right_front_input_topic": "/sim/lidar/right/front/points",
                    "right_rear_input_topic": "/sim/lidar/right/rear/points",
                    "output_topic": "/livox/lidar",
                    "output_frame_id": "sim_lidar",
                    "reliable_input": _as_bool(LaunchConfiguration("reliable_lidar_input", default="false").perform(context)),
                    "left_sensor_pose": [-0.0496, 0.352530918687, 0.025034550672437105, -0.5835987756, 0.0, 0.0],
                    "right_sensor_pose": [-0.0496, 0.047469081313, 0.025034550672437105, 0.5835987756, 0.0, 0.0],
                    "pattern_file": mid360_pattern_path,
                    "pattern_points_per_frame": 20000,
                    "sync_tolerance_ms": 5.0,
                    "vertical_min_deg": -7.3,
                    "vertical_max_deg": 52.3,
                    "scan_period": 0.1,
                }],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
        ],
    )

    # 2026-11-17: laserMapping 从组件容器改为独立进程。launch_ros 的组件加载动作偶发
    # 丢失 load_node 服务请求/响应, 导致 laserMapping 加载无限挂死(容器收到 adapter
    # 加载、收不到 laserMapping 加载, launch 干等)。独立进程启动不经过该服务, 消除
    # 挂死点; 代价是 adapter→laserMapping 退化为 DDS 进程间传输(仅仿真, 带宽足够)。
    # 真机仍用组件容器零拷贝链路, 不受影响。
    point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="laserMapping",
        output="screen",
        parameters=[point_lio_path, point_lio_overrides],
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("navi2"), "launch", "navigation_launch.py"
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": configured_nav2_params,
            "autostart": "true",
            "use_composition": "False",
            "planner_container_name": "livox_pointlio_container",
            # 定位恢复(LIO热重启+GICP全局搜索)期间 planner 可能心跳饿死,
            # 放宽 bond 超时防止 lifecycle 拆栈+容器 cleanup segfault。真机走默认 4.0。
            "bond_timeout": "600.0",
            "log_level": LaunchConfiguration("log_level"),
        }.items(),
    )

    localization_actions = []
    icp_config = world_config.get("icp", {})
    if use_icp and bool(icp_config.get("enable", False)):
        pcd_path = os.path.join(package_share, icp_config["target_pcd"])
        if not os.path.isfile(pcd_path):
            raise RuntimeError(f"model PCD does not exist: {pcd_path}")
        pcd_to_map_x, pcd_to_map_y, pcd_to_map_yaw = [
            float(value) for value in icp_config["pcd_to_map"]
        ]
        delta_x = fusion_x - pcd_to_map_x
        delta_y = fusion_y - pcd_to_map_y
        cos_yaw = math.cos(pcd_to_map_yaw)
        sin_yaw = math.sin(pcd_to_map_yaw)
        initial_pose = [
            cos_yaw * delta_x + sin_yaw * delta_y,
            -sin_yaw * delta_x + cos_yaw * delta_y,
            0.0,
            0.0,
            0.0,
            yaw - pcd_to_map_yaw,
        ]
        localization_actions.extend([
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_pcd_map",
                output="screen",
                arguments=[
                    str(pcd_to_map_x), str(pcd_to_map_y), "0",
                    str(pcd_to_map_yaw), "0", "0", "map", "pcd_map",
                ],
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="icp_relocalization",
                executable="gicp_node",
                name="gicp_relocalization_node",
                output="screen",
                parameters=[
                    gicp_path,
                    {
                        "use_sim_time": True,
                        "target_pcd_file": pcd_path,
                        "initial_pose": initial_pose,
                        "default_pose_on_timeout": initial_pose,
                        "enable_continuous_relocalization": gicp_continuous,
                        "results.enable": bool(gicp_results_path),
                        "results.path": gicp_results_path or "/tmp/gicp_sim_results.csv",
                        "gicp.min_inlier_ratio": float(
                            icp_config["min_inlier_ratio"]
                        ),
                        "gicp.min_overlap_ratio": float(
                            icp_config["min_overlap_ratio"]
                        ),
                    },
                ],
            ),
        ])
    else:
        localization_actions.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_camera_init",
            output="screen",
            arguments=[
                str(fusion_x), str(fusion_y), "0", str(yaw), "0", "0", "map", "camera_init"
            ],
            parameters=[{"use_sim_time": True}],
        ))

    cleanup = []
    if temporary_model:
        def remove_temporary_model(_context):
            if os.path.exists(temporary_model):
                os.unlink(temporary_model)
            return []
        cleanup.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=remove_temporary_model)
        ])))
    return cleanup + [
        gazebo,
        spawn_robot,
        bridge,
        imu_filter,
        point_lio_container,
        point_lio_node,
        *localization_actions,
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": map_path, "use_sim_time": True}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "autostart": True,
                "node_names": ["map_server"],
            }],
        ),
        navigation,
        Node(
            package="sentry_simulation",
            executable="sentry_sim_cmd_adapter",
            name="sentry_sim_cmd_adapter",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "chassis_type": chassis_type,
                "max_translation_speed": LaunchConfiguration("max_translation_speed"),
            }],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration("rviz")),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=[
                "-d", os.path.join(get_package_share_directory("navi2"), "config", "our.rviz")
            ],
            parameters=[{"use_sim_time": True}],
        ),
    ]


def generate_launch_description():
    installed_package_share = get_package_share_directory("sentry_simulation")
    package_share = os.environ.get(
        "SENTRY_SIMULATION_SHARE", installed_package_share
    )
    if not os.path.isfile(os.path.join(package_share, "package.xml")):
        raise RuntimeError(
            f"sentry_simulation share directory is invalid: {package_share}"
        )
    return LaunchDescription([
        DeclareLaunchArgument(
            "world", default_value="rmuc_2025",
            description="rmuc_2024, rmul_2024, rmuc_2025, rmuc_2026, or rmul_2025",
        ),
        DeclareLaunchArgument(
            "chassis_type", default_value="omni", description="omni or diff"
        ),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_icp", default_value="true"),
        DeclareLaunchArgument("gicp_continuous", default_value="false"),
        DeclareLaunchArgument("gicp_results_path", default_value=""),
        DeclareLaunchArgument("vertical_dynamic_acceleration_limit", default_value="0.0"),
        DeclareLaunchArgument("reliable_lidar_input", default_value="false"),
        DeclareLaunchArgument("integrated_imu", default_value="false"),
        DeclareLaunchArgument("integrated_imu_planar_limit", default_value="4.0"),
        DeclareLaunchArgument("max_translation_speed", default_value="0.0"),
        DeclareLaunchArgument("x_drive_gain", default_value=""),
        DeclareLaunchArgument("x_drive_force_limit", default_value=""),
        DeclareLaunchArgument("spawn_x", default_value=""),
        DeclareLaunchArgument("spawn_y", default_value=""),
        DeclareLaunchArgument("spawn_z", default_value=""),
        DeclareLaunchArgument("spawn_yaw", default_value=""),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("point_lio_runtime_log", default_value="false"),
        DeclareLaunchArgument("point_lio_runtime_log_path", default_value="/tmp/point_lio_sim_log"),
        DeclareLaunchArgument("point_lio_imu_en", default_value="true"),
        DeclareLaunchArgument("point_lio_base_link_real_yaw", default_value="true"),
        DeclareLaunchArgument("vehicle_model_path", default_value=""),
        OpaqueFunction(function=_launch_setup, args=[package_share]),
    ])
