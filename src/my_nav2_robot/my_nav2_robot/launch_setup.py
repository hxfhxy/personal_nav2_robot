"""Build the simulation and navigation launch actions from config/launch.json."""

import json
import math
import os
from pathlib import Path
import shlex
import shutil
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    SetEnvironmentVariable, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_PLUGINS = {
    'planner': ('planner_server', 'GridBased', {
        'navfn': 'nav2_navfn_planner/NavfnPlanner',
        'astar': 'my_nav2_planner/MyAStarPlanner'}),
    'controller': ('controller_server', 'FollowPath', {
        'dwb': 'dwb_core::DWBLocalPlanner',
        'dwa': 'my_nav2_controller/MyDWAController'}),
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
    'slam', 'mapping_3d', 'gui', 'rviz', 'local_only', 'use_sim_time',
    'simulation_rviz', 'joint_state_gui',
)
_PATHS = (
    'world', 'map', 'mapping_directory', 'params_file', 'frontend_params_file',
    'mapping_params_file', 'view_map_file',
)
_SPAWN = ('x_pose', 'y_pose', 'z_pose')


def _read_settings(path):
    try:
        settings = json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError) as error:
        raise RuntimeError(f'Cannot read {path}: {error}') from error
    if not isinstance(settings, dict):
        raise RuntimeError(f'{path} must contain a JSON object.')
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


def _robot_description(share, lidar_type):
    xacro = shlex.quote(str(share / 'urdf/robot.urdf.xacro'))
    return ParameterValue(Command(['xacro ', xacro, ' lidar_type:=', lidar_type]), value_type=str)


def _display_actions(settings, share):
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': _robot_description(share, settings['lidar_type'])}]),
    ]
    if settings['joint_state_gui']:
        actions.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'))
    if settings['rviz']:
        actions.append(_rviz(share / 'rviz/model.rviz', False))
    return actions


def _gazebo_actions(settings, share, config_dir, odom_source, mapping_enabled):
    use_sim_time = settings['use_sim_time']
    clock = {'use_sim_time': use_sim_time}
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    house = Path(get_package_share_directory('turtlebot3_gazebo')) / 'worlds/turtlebot3_house.world'
    world = _path(settings['world'], config_dir, house)
    actions = [
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', '/usr/share/gazebo-11/models'),
        AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/gzserver.launch.py')),
            launch_arguments={'world': world, 'pause': 'false', 'verbose': 'false'}.items()),
    ]
    if settings['gui']:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/gzclient.launch.py'))))
    description = _robot_description(share, settings['lidar_type'])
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
    actions.append(Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'my_nav2_robot',
                   '-x', str(settings['x_pose']), '-y', str(settings['y_pose']),
                   '-z', str(settings['z_pose']), '-timeout', '120'],
        parameters=[clock]))
    return actions


def _navigation_actions(settings, share, config_dir):
    params_file = _prepare_nav2_params(settings, share, config_dir)
    nav2 = Path(get_package_share_directory('nav2_bringup')) / 'launch'
    use_sim_time = settings['use_sim_time']
    launch_args = {'use_sim_time': str(use_sim_time).lower(),
                   'params_file': params_file, 'autostart': 'true'}
    actions = []
    delayed = []
    if settings['slam']:
        delayed.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'slam_launch.py')),
            launch_arguments=launch_args.items()))
    else:
        delayed.append(Node(package='nav2_map_server', executable='map_server', name='map_server',
                            output='screen', parameters=[params_file]))
        lifecycle_nodes = ['map_server']
        if settings['localization'] == 'amcl':
            delayed.append(Node(package='nav2_amcl', executable='amcl', name='amcl',
                                output='screen', parameters=[params_file]))
            lifecycle_nodes.append('amcl')
        else:
            actions.append(Node(
                package='tf2_ros', executable='static_transform_publisher', name='static_map_to_odom',
                arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                parameters=[{'use_sim_time': use_sim_time}]))
        delayed.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                         'node_names': lifecycle_nodes}]))
    delayed.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2 / 'navigation_launch.py')),
        launch_arguments={**launch_args, 'use_composition': 'False'}.items()))
    actions.append(TimerAction(period=5.0, actions=delayed))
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
    actions.extend(_gazebo_actions(settings, share, config_dir, odom_source, mapping_enabled))
    if mode == 'navigation':
        localization = '2D SLAM' if settings['slam'] else settings['localization']
        plugins = '/'.join(settings[key] for key in ('planner', 'controller', 'smoother'))
        actions.append(LogInfo(
            msg=f'Odometry: {odom_source}; localization: {localization}; plugins: {plugins}; '
                f'3D mapping: {mapping_enabled}'))
        if settings['rviz']:
            actions.append(_rviz(share / 'rviz/nav2.rviz', settings['use_sim_time']))
        actions.extend(_navigation_actions(settings, share, config_dir))
    elif mode == 'mapping_3d' and settings['rviz']:
        mapper = Path(get_package_share_directory('my_nav2_mapping'))
        actions.append(_rviz(mapper / 'rviz/mapping.rviz', settings['use_sim_time']))
    elif mode == 'simulation' and settings['simulation_rviz']:
        actions.append(_rviz(share / 'rviz/model.rviz', settings['use_sim_time']))
    return actions


def launch_robot(mode=None):
    """Use the configured mode, or a fixed entry point for an individual activity."""
    return LaunchDescription([OpaqueFunction(function=_launch_setup, kwargs={'mode_override': mode})])
