"""Build the simulation and navigation launch actions from config/launch.json."""

import errno
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import socket
import tempfile
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.parameter_descriptions import ParameterValue


_PLUGINS = {
    'planner': ('planner_server', 'GridBased', {
        'navfn': 'nav2_navfn_planner/NavfnPlanner',
        'astar': 'my_nav2_planner/MyAStarPlanner'}),
    'controller': ('controller_server', 'FollowPath', {
        'dwb': 'dwb_core::DWBLocalPlanner',
        'dwa': 'my_nav2_controller/MyDWAController',
        'mpc': 'my_nav2_controller/MyMPCController'}),
    'smoother': ('smoother_server', 'SmoothPath', {
        'simple': 'nav2_smoother::SimpleSmoother',
        'qp': 'my_nav2_smoother/MyQpSmoother'}),
}
_CHOICES = {
    'mode': ('navigation', 'mapping_3d', 'simulation', 'display', 'view_map'),
    'odom_source': ('gicp', 'ground_truth'),
    'simulation_odom_source': ('gicp', 'ground_truth'),
    'localization': ('amcl', 'ground_truth'),
    'frontend_mode': ('scan_to_scan', 'scan_to_submap'),
    'lidar_type': ('gpu_ray', 'ray'),
    **{key: tuple(entry[2]) for key, entry in _PLUGINS.items()},
}
_BOOLEANS = (
    'slam', 'mapping_3d', 'dynamic_obstacles', 'gui', 'rviz', 'local_only', 'use_sim_time',
    'simulation_rviz', 'joint_state_gui', 'use_imu',
)
_PATHS = (
    'world', 'map', 'mapping_directory', 'params_file', 'frontend_params_file',
    'mapping_params_file', 'view_map_file',
)
_SPAWN = ('x_pose', 'y_pose', 'z_pose')


_JSONC_TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|//[^\n]*|/\*[\s\S]*?\*/')


def _strip_json_comments(text):
    def replace(match):
        token = match.group(0)
        return token if token.startswith('"') else '\n' * token.count('\n')

    return _JSONC_TOKEN.sub(replace, text)


def _read_settings(path):
    try:
        raw = path.read_text(encoding='utf-8-sig')
        settings = json.loads(_strip_json_comments(raw))
    except (OSError, ValueError) as error:
        raise RuntimeError(f'Cannot read {path}: {error}') from error
    if not isinstance(settings, dict):
        raise RuntimeError(f'{path} must contain a JSON object.')
    settings.setdefault('use_imu', False)  # 旧配置沿用纯雷达里程计。
    expected = set(_CHOICES) | set(_BOOLEANS) | set(_PATHS) | set(_SPAWN) | {'view_map_frame'}
    unknown = settings.keys() - expected
    if unknown:
        raise RuntimeError(f'{path}: unknown settings {", ".join(sorted(unknown))}')
    for key, choices in _CHOICES.items():
        if settings.get(key) not in choices:
            raise RuntimeError(f'{path}: "{key}" must be one of {", ".join(choices)}.')
    for key in _BOOLEANS:
        if not isinstance(settings.get(key), bool):
            raise RuntimeError(f'{path}: "{key}" must be a JSON boolean (true or false).')
    for key in _PATHS:
        if not isinstance(settings.get(key), str):
            raise RuntimeError(f'{path}: "{key}" must be a string. Use "" for the default.')
    frame = settings.get('view_map_frame')
    if not isinstance(frame, str) or not frame.strip():
        raise RuntimeError(f'{path}: "view_map_frame" must be a nonempty frame name.')
    for key in _SPAWN:
        value = settings.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise RuntimeError(f'{path}: "{key}" must be a finite number.')
    return settings


def _path(value, config_dir, default=''):
    if not value.strip():
        return str(default)
    path = Path(os.path.expandvars(value.strip())).expanduser()
    return str(config_dir / path)


def _cache_map(map_yaml, cache_dir):
    with open(map_yaml, encoding='utf-8') as source:
        data = yaml.safe_load(source)
    image = Path(data['image']).expanduser()
    if not image.is_absolute():
        image = Path(map_yaml).parent / image
    data['image'] = 'map_image' + image.suffix
    shutil.copy2(image, cache_dir / data['image'])
    cached = cache_dir / 'map.yaml'
    cached.write_text(yaml.safe_dump(data), encoding='utf-8')
    return str(cached)


def _prepare_nav2_params(settings, share, config_dir):
    param_path = _path(settings['params_file'], config_dir, share / 'config/nav2_params.yaml')
    with open(param_path, encoding='utf-8') as source:
        params = yaml.safe_load(source)

    def set_clock(value):
        if isinstance(value, dict):
            for key, child in value.items():
                if key == 'ros__parameters':
                    child['use_sim_time'] = settings['use_sim_time']
                set_clock(child)

    set_clock(params)
    for key, (server, instance, plugins) in _PLUGINS.items():
        params[server]['ros__parameters'][instance]['plugin'] = plugins[settings[key]]

    # Humble rewrites these resources more reliably under an ASCII path.
    cache_dir = Path(tempfile.mkdtemp(prefix='my_nav2_robot_'))
    if not settings['slam']:
        map_yaml = _path(settings['map'], config_dir, share / 'maps/house.yaml')
        params['map_server']['ros__parameters']['yaml_filename'] = _cache_map(map_yaml, cache_dir)
    amcl = params['amcl']['ros__parameters']
    amcl['tf_broadcast'] = True
    amcl['initial_pose']['x'] = float(settings['x_pose'])
    amcl['initial_pose']['y'] = float(settings['y_pose'])
    bt = params['bt_navigator']['ros__parameters']
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        source = Path(bt[key].replace('$(find-pkg-share my_nav2_robot)', str(share)))
        cached = cache_dir / source.name
        shutil.copy2(source, cached)
        bt[key] = str(cached)
    cached = cache_dir / 'nav2_params.yaml'
    cached.write_text(yaml.safe_dump(params, allow_unicode=True), encoding='utf-8')
    return str(cached)


def _rviz(config, use_sim_time):
    return Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                arguments=['-d', str(config)], parameters=[{'use_sim_time': use_sim_time}])


def _live_mapping_rviz_config(share, *, navigation):
    nav_config = yaml.safe_load((share / 'rviz/nav2.rviz').read_text(encoding='utf-8'))
    mapping_path = Path(get_package_share_directory('my_nav2_mapping')) / 'rviz/mapping.rviz'
    mapping_config = yaml.safe_load(mapping_path.read_text(encoding='utf-8'))
    nav_view = nav_config['Visualization Manager']
    mapping_view = mapping_config['Visualization Manager']

    if navigation:
        views = nav_view['Views']
        top_down = {**views['Current'], 'Angle': 0.0, 'Scale': 65.0}
        orbit_3d = {
            **mapping_view['Views']['Current'],
            'Distance': 13.0,
            'Pitch': 0.72,
            'Yaw': -1.0,
            'Target Frame': '<Fixed Frame>',
        }
        # 导航 + 三维建图默认直接进入可自由旋转的 3D Orbit 视角，Nav2 Goal 仍可直接点地面下发目标。
        views['Current'] = {**orbit_3d, 'Name': 'Current View'}
        views['Saved'] = (views.get('Saved') or []) + [
            {**orbit_3d, 'Name': '3D Point Cloud'},
            {**top_down, 'Name': '2D Navigation'},
        ]
        nav_config.setdefault('Window Geometry', {}).update({'Hide Right Dock': False})
        nav_config['Window Geometry'].setdefault('Views', {})['collapsed'] = False
        # 同步深炭灰蓝背景与 1 px 精细三维点云风格，隐藏冗余 2D/体素/原始点云叠加层。
        if 'Background Color' in mapping_view.get('Global Options', {}):
            nav_view.setdefault('Global Options', {})['Background Color'] = (
                mapping_view['Global Options']['Background Color']
            )
        for display in nav_view['Displays']:
            if display.get('Class') == 'rviz_default_plugins/Map' and display.get('Name') == 'Map':
                display.update(Alpha=0.25, **{'Draw Behind': True})
            if display.get('Name') in ('Grid', 'Lidar', 'Frontend Submap', 'Frontend Keyframes'):
                display.update(Enabled=False, Value=False)
            for sub in display.get('Displays', []):
                if sub.get('Name') in ('Global Costmap', 'Local Costmap', 'VoxelGrid'):
                    sub.update(Enabled=False, Value=False)
        for display in mapping_view['Displays']:
            if display.get('Topic', {}).get('Value', '').startswith('/mapping/'):
                nav_view['Displays'].append(dict(display))
        nav_view['Displays'].append({
            'Class': 'rviz_default_plugins/PointCloud2',
            'Name': 'Dynamic Obstacles',
            'Enabled': True,
            'Value': True,
            'Topic': {
                'Value': '/dynamic_points',
                'Depth': 5,
                'Reliability Policy': 'Reliable',
                'Durability Policy': 'Volatile',
            },
            'Style': 'Points',
            'Size (Pixels)': 2,
            'Size (m)': 0.05,
            'Color Transformer': 'FlatColor',
            'Color': '255; 90; 40',
            'Alpha': 0.85,
            'Decay Time': 0,
        })
        nav_view['Displays'].append({
            'Class': 'rviz_default_plugins/MarkerArray',
            'Name': 'Dynamic Tracks',
            'Enabled': True,
            'Value': True,
            'Topic': {
                'Value': '/dynamic_markers',
                'Depth': 5,
                'Reliability Policy': 'Reliable',
                'Durability Policy': 'Volatile',
            },
        })
        config = nav_config
    else:
        robot_model = next(display for display in nav_view['Displays']
                           if display['Class'] == 'rviz_default_plugins/RobotModel')
        mapping_view['Displays'].insert(1, robot_model)
        config = mapping_config

    cached = Path(tempfile.mkdtemp(prefix='my_nav2_rviz_')) / 'live_mapping.rviz'
    cached.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    return cached


def _robot_description(share, settings):
    xacro = shlex.quote(str(share / 'urdf/robot.urdf.xacro'))
    return ParameterValue(Command([
        'xacro ', xacro, ' lidar_type:=', settings['lidar_type'],
        ' use_imu:=', str(settings['use_imu']).lower()]), value_type=str)


def _display_actions(settings, share):
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': _robot_description(share, settings)}]),
    ]
    if settings['joint_state_gui']:
        actions.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'))
    if settings['rviz']:
        actions.append(_rviz(share / 'rviz/model.rviz', False))
    return actions


def _gazebo_master_uri(configured_uri):
    if configured_uri.rstrip('/') not in ('', 'http://localhost:11345', 'http://127.0.0.1:11345'):
        return configured_uri

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        # Gazebo Classic binds its master port on all IPv4 interfaces.
        try:
            probe.bind(('', 11345))
        except OSError as error:
            if error.errno != errno.EADDRINUSE:
                raise
            probe.bind(('', 0))
        port = probe.getsockname()[1]
    return f'http://127.0.0.1:{port}'


def _gazebo_actions(settings, share, config_dir, odom_source, mapping_enabled):
    use_sim_time = settings['use_sim_time']
    clock = {'use_sim_time': use_sim_time}
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    house = Path(get_package_share_directory('turtlebot3_gazebo')) / 'worlds/turtlebot3_house.world'
    world_path = Path(_path(settings['world'], config_dir, house)).resolve()
    if not world_path.is_file():
        raise RuntimeError(f'Gazebo world from "world" does not exist: {world_path}')
    world = str(world_path)
    actions = [
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', '/usr/share/gazebo-11/models'),
        AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11'),
    ]
    # 自动识别外部仿真世界（如 AWS RoboMaker）附带的 models/ 与相对 file://models/... 资源目录。
    seen_model_dirs = set()
    for candidate_root in (world_path.parent, *world_path.parents[:3]):
        models_dir = candidate_root / 'models'
        if models_dir.is_dir() and models_dir not in seen_model_dirs:
            seen_model_dirs.add(models_dir)
            actions.append(AppendEnvironmentVariable('GAZEBO_MODEL_PATH', str(models_dir)))
            actions.append(AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', str(candidate_root)))
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/gzserver.launch.py')),
            launch_arguments={
                'world': world, 'pause': 'false', 'verbose': 'true', 'server_required': 'true',
            }.items()))
    description = _robot_description(share, settings)
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{**clock, 'robot_description': description}]))
    if odom_source == 'ground_truth':
        actions.append(Node(package='my_nav2_robot', executable='ground_truth_tf.py',
                            name='ground_truth_tf', parameters=[clock], output='screen'))
    else:
        frontend_share = Path(get_package_share_directory('my_nav2_frontend'))
        params = _path(settings['frontend_params_file'], config_dir,
                       frontend_share / 'config/frontend_params.yaml')
        actions.append(Node(
            package='my_nav2_frontend', executable='gicp_frontend', name='gicp_frontend',
            parameters=[params, {**clock, 'publish_navigation_odom': True,
                                 'use_imu': settings['use_imu'],
                                 'alignment_mode': settings['frontend_mode'],
                                 'publish_mapping_keyframes': mapping_enabled}],
            output='screen'))
    if mapping_enabled:
        mapping_share = Path(get_package_share_directory('my_nav2_mapping'))
        params = _path(settings['mapping_params_file'], config_dir,
                       mapping_share / 'config/mapping_params.yaml')
        actions.append(Node(
            package='my_nav2_mapping', executable='cloud_mapper', name='cloud_mapper',
            parameters=[params, {**clock,
                                 'archive_directory': _path(settings['mapping_directory'], config_dir)}],
            output='screen'))
    # 源头动静分离节点：将 /points 与 /scan 拆分为 /static_points、/dynamic_points、/static_scan 和 /dynamic_clusters
    actions.append(Node(
        package='my_nav2_costmap', executable='dynamic_point_filter', name='dynamic_point_filter',
        parameters=[clock], output='screen'))
    spawn_entity = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'my_nav2_robot',
                   '-x', str(settings['x_pose']), '-y', str(settings['y_pose']),
                   '-z', str(settings['z_pose']), '-timeout', '120'],
        parameters=[clock])
    post_spawn = []
    if settings['gui']:
        post_spawn.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/gzclient.launch.py'))))
    if settings['dynamic_obstacles'] and 'bookstore' in world_path.name.lower():
        post_spawn.append(Node(
            package='my_nav2_robot', executable='dynamic_obstacles.py',
            name='dynamic_obstacles', output='screen',
            parameters=[{**clock, 'world_file': world}]))
    if post_spawn:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=spawn_entity,
            on_exit=lambda event, _: post_spawn if event.returncode == 0 else [])))
    actions.append(spawn_entity)
    return actions


def _navigation_actions(settings, share, config_dir):
    params_file = _prepare_nav2_params(settings, share, config_dir)
    nav2 = Path(get_package_share_directory('nav2_bringup')) / 'launch'
    use_sim_time = settings['use_sim_time']
    launch_args = {'use_sim_time': str(use_sim_time).lower(),
                   'params_file': params_file, 'autostart': 'true'}
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2 / 'navigation_launch.py')),
        launch_arguments={**launch_args, 'use_composition': 'False'}.items())
    if settings['slam']:
        slam = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'slam_launch.py')),
            launch_arguments=launch_args.items())
        # 先启动 slam_toolbox 发布初始 /map 与 map -> odom，2 秒后再起 Nav2 避免代价地图启动时缺 TF。
        return [
            TimerAction(period=5.0, actions=[slam]),
            TimerAction(period=7.0, actions=[navigation]),
        ]

    actions = []
    map_server = LifecycleNode(
        package='nav2_map_server', executable='map_server', name='map_server', namespace='',
        output='screen', parameters=[params_file])
    localizers = [map_server]
    lifecycle_nodes = ['map_server']
    if settings['localization'] == 'amcl':
        localizers.append(LifecycleNode(
            package='nav2_amcl', executable='amcl', name='amcl', namespace='',
            output='screen', parameters=[params_file]))
        lifecycle_nodes.append('amcl')
    else:
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='static_map_to_odom',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[{'use_sim_time': use_sim_time}]))
    localization_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                     'node_names': lifecycle_nodes}])
    # Start the costmaps once the nodes that provide the static map and localization are up.
    actions.append(RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=localizers[-1], goal_state='active', entities=[navigation],
        handle_once=True)))
    actions.append(TimerAction(period=5.0, actions=[
        *localizers, TimerAction(period=1.0, actions=[localization_manager]),
    ]))
    return actions


def _launch_setup(context, mode_override):
    share = Path(get_package_share_directory('my_nav2_robot'))
    config_path = Path(
        context.environment.get('MY_NAV2_LAUNCH_CONFIG') or share / 'config/launch.json').resolve()
    settings = _read_settings(config_path)
    mode = mode_override or settings['mode']
    config_dir = config_path.parent
    actions = [
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1' if settings['local_only'] else '0'),
        LogInfo(msg=f'Launch settings: {config_path} (mode={mode})'),
    ]
    if mode == 'display':
        return actions + _display_actions(settings, share)
    if mode == 'view_map':
        mapper = Path(get_package_share_directory('my_nav2_mapping'))
        actions.extend([
            SetEnvironmentVariable('MY_NAV2_LAUNCH_CONFIG', str(config_path)),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(mapper / 'launch/view_map.launch.py'))),
        ])
        return actions

    odom_key = 'simulation_odom_source' if mode == 'simulation' else 'odom_source'
    odom_source = settings[odom_key]
    mapping_enabled = mode == 'mapping_3d' or settings['mapping_3d']
    if mapping_enabled and (odom_source != 'gicp' or settings['frontend_mode'] != 'scan_to_submap'):
        raise RuntimeError(f'{config_path}: 3D mapping requires "{odom_key}": "gicp" '
                           'and "frontend_mode": "scan_to_submap".')
    if (mode == 'navigation' and not settings['slam'] and
            settings['localization'] == 'ground_truth' and odom_source != 'ground_truth'):
        raise RuntimeError(f'{config_path}: "localization": "ground_truth" requires '
                           '"odom_source": "ground_truth".')
    master_uri = _gazebo_master_uri(context.environment.get('GAZEBO_MASTER_URI', ''))
    # Classic 11 serves scene information over Ignition Transport, outside the master port.
    partition = f'my_nav2_robot_{uuid4().hex}'
    actions.extend([
        LogInfo(msg=f'Gazebo master: {master_uri} (IGN_PARTITION={partition})'),
        SetEnvironmentVariable('GAZEBO_MASTER_URI', master_uri),
        SetEnvironmentVariable('IGN_PARTITION', partition),
    ])
    actions.extend(_gazebo_actions(settings, share, config_dir, odom_source, mapping_enabled))
    if mode == 'navigation':
        localization = '2D SLAM' if settings['slam'] else settings['localization']
        plugins = '/'.join(settings[key] for key in ('planner', 'controller', 'smoother'))
        actions.append(LogInfo(
            msg=f'Odometry: {odom_source}; localization: {localization}; plugins: {plugins}; '
                f'3D mapping: {mapping_enabled}'))
        if settings['rviz']:
            rviz_config = (_live_mapping_rviz_config(share, navigation=True)
                           if mapping_enabled else share / 'rviz/nav2.rviz')
            actions.append(_rviz(rviz_config, settings['use_sim_time']))
        actions.extend(_navigation_actions(settings, share, config_dir))
    elif mode == 'mapping_3d' and settings['rviz']:
        actions.append(_rviz(
            _live_mapping_rviz_config(share, navigation=False), settings['use_sim_time']))
    elif mode == 'simulation' and settings['simulation_rviz']:
        actions.append(_rviz(share / 'rviz/model.rviz', settings['use_sim_time']))
    return actions


def launch_robot(mode=None):
    """Use the configured mode, or a fixed entry point for an individual activity."""
    return LaunchDescription([OpaqueFunction(function=_launch_setup, kwargs={'mode_override': mode})])
