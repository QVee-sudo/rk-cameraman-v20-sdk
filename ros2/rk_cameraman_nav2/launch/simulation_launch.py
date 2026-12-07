"""启动机器人仿真、DWB 控制器和碰撞监控器。"""

import atexit
import fcntl
import math
import os
from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler,
    SetEnvironmentVariable, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from rk_cameraman_nav2.velocity_safety import GUIDED_STOP_HALF_WIDTH_M, command_limits, front_stop_m

PACKAGE = 'rk_cameraman_nav2'
SCENES = ('flat', 'box', 'wall', 'follow-room')
BOOLEAN_CHOICES = ('false', 'true')


def _write_nav2_params(template, output, speed, depth_range):
    parameters = yaml.safe_load(template.read_text())
    speed, yaw_rate = command_limits('guided', speed)
    planner = parameters['controller_server']['ros__parameters']['FollowPath']
    planner.update(
        max_vel_x=speed, max_speed_xy=speed, max_vel_theta=yaw_rate,
        acc_lim_x=.74, decel_lim_x=-.74, vx_samples=11,
        forward_prune_distance=round(speed * planner['sim_time'] + .80, 2),
    )
    costmap = parameters['local_costmap']['local_costmap']['ros__parameters']
    extent = math.ceil(2 * depth_range + 1.)
    costmap.update(width=extent, height=extent)
    if speed > 1.45:
        costmap['resolution'] = .10
        planner.update(linear_granularity=.05, publish_evaluation=False)
    observations = costmap['obstacles']
    observations['marking']['obstacle_max_range'] = depth_range
    observations['clearing']['raytrace_max_range'] = depth_range
    stop = round(front_stop_m(speed), 3)
    half = GUIDED_STOP_HALF_WIDTH_M
    parameters['collision_monitor']['ros__parameters']['front_stop']['points'] = [
        stop, half, stop, -half, -.20, -half, -.20, half,
    ]
    path = output / 'nav2_params.yaml'
    path.write_text(yaml.safe_dump(parameters, sort_keys=False))
    return str(path)


def _shutdown_on_exit(process, allow_success=False):
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if allow_success and event.returncode == 0:
            return [EmitEvent(event=Shutdown(reason='RViz closed'))]
        raise RuntimeError(f'{event.process_name} exited unexpectedly with code {event.returncode}')

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    scene = value('scene')
    speed = float(value('max_speed'))
    if not 1. <= speed <= 3.:
        raise ValueError('max_speed must be within 1 to 3 m/s')
    stop = front_stop_m(speed)
    depth_range = float(value('depth_range')) if value('depth_range') else max(4.5, stop + 1.5)
    if not max(2.5, stop + .30) <= depth_range <= 12.:
        raise ValueError('depth_range must cover the stop region and be at most 12 m')
    duration = float(value('duration'))
    if not math.isfinite(duration) or duration < 0.:
        raise ValueError('duration must be a nonnegative number')

    domain = context.environment.get('ROS_DOMAIN_ID', '79')
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        raise ValueError('ROS_DOMAIN_ID must be in 0–232')
    lock_path = Path(os.environ.get('XDG_RUNTIME_DIR', '/tmp')) / f'v20-nav2-{os.getuid()}-{domain}.lock'
    lock = lock_path.open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError(f'ROS domain {domain} already has a V20 navigation stack') from exc
    atexit.register(lock.close)

    output = Path(value('output_dir')).resolve() if value('output_dir') else Path(mkdtemp(prefix='v20-nav2-'))
    if value('output_dir'):
        output.mkdir(parents=True, exist_ok=False)
    share = get_package_share_path(PACKAGE)
    params = [_write_nav2_params(share / 'config/nav2_params.yaml', output, speed, depth_range)]
    world = value('world') or ('follow_room' if scene == 'follow-room' else 'track')
    bridge_args = [
        '--world', world, '--scene', scene, '--pace', 'guided', '--nav-speed', str(speed),
        '--depth-range', str(depth_range), '--log', str(output / 'simulation.csv'),
    ]
    if value('hil'):
        bridge_args.extend(['--hil', value('hil')])
    if value('gimbal_rgb') == 'true' or scene == 'follow-room':
        bridge_args.append('--gimbal-rgb')
    avoidance_args = [
        '--reference', 'external', '--pace', 'guided', '--nav-speed', str(speed),
        '--log', str(output / 'commands.csv'),
    ]
    if scene == 'box':
        avoidance_args.append('--stop-corridor-clearance')

    processes = [
        Node(package=PACKAGE, executable='mujoco_bridge', arguments=bridge_args, output='log'),
        Node(package=PACKAGE, executable='avoidance_coordinator', arguments=avoidance_args, output='log'),
        Node(package='nav2_controller', executable='controller_server', parameters=params, output='log',
             remappings=[('cmd_vel', '/avoidance/cmd_vel_raw')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', parameters=params, output='log'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', parameters=params, output='log'),
    ]
    actions = [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', context.environment.get('ROS_LOCALHOST_ONLY', '1')),
        SetEnvironmentVariable('MUJOCO_GL', context.environment.get('MUJOCO_GL', 'egl')),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', context.environment.get('OPENBLAS_NUM_THREADS', '1')),
        SetEnvironmentVariable('LP_NUM_THREADS', context.environment.get('LP_NUM_THREADS', '2')),
        LogInfo(msg=f'V20 Nav2 · ROS_DOMAIN_ID={domain} · {output}'),
    ]
    actions.extend(_shutdown_on_exit(process) for process in processes)
    actions.extend(processes)
    if value('rviz') == 'true':
        rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/avoidance.rviz')],
                    parameters=[{'use_sim_time': True}], output='log')
        actions.extend([_shutdown_on_exit(rviz, allow_success=True), rviz])
    if duration:
        actions.append(TimerAction(period=duration, actions=[EmitEvent(event=Shutdown(reason='Duration reached'))]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='box', choices=SCENES),
        DeclareLaunchArgument('world', default_value='', description='SDK world name or custom MJCF path'),
        DeclareLaunchArgument('max_speed', default_value='1.30', description='Forward speed limit in m/s'),
        DeclareLaunchArgument('depth_range', default_value='', description='Override depth cutoff in metres'),
        DeclareLaunchArgument('hil', default_value='', description='HIL YAML profile or loopback'),
        DeclareLaunchArgument('gimbal_rgb', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('rviz', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('duration', default_value='0', description='Wall time in seconds, 0 runs until stopped'),
        DeclareLaunchArgument('output_dir', default_value='', description='New directory for simulation CSV logs'),
        OpaqueFunction(function=_setup),
    ])
