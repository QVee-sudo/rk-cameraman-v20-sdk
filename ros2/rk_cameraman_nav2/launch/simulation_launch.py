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

from rk_cameraman_nav2.velocity_safety import (CONTROLLER_SPEED_TOPIC, GUIDED_STOP_HALF_WIDTH_M, NEAR_STOP_M,
                                               command_limits, front_stop_m)

PACKAGE = 'rk_cameraman_nav2'
MANUAL_SCENES = ('follow-open', 'follow-sight')
FOLLOW_SCENES = ('follow-room', *MANUAL_SCENES)
SCENES = ('flat', 'box', 'wall', *FOLLOW_SCENES)
BOOLEAN_CHOICES = ('false', 'true')


def _write_nav2_params(template, output, speed, depth_range, reference='external', *,
                       dynamic_stop=False, diagnostic_candidates=False):
    parameters = yaml.safe_load(template.read_text())
    speed, yaw_rate = command_limits('guided', speed)
    controller = parameters['controller_server']['ros__parameters']
    if reference == 'visual' or dynamic_stop:
        controller['speed_limit_topic'] = CONTROLLER_SPEED_TOPIC
    if reference == 'visual':
        controller['controller_plugins'].append('Align')
        controller['goal_checker_plugins'].append('alignment_checker')
        controller['alignment_checker'] = dict(
            plugin='nav2_controller::SimpleGoalChecker', xy_goal_tolerance=.11,
            yaw_goal_tolerance=.06, stateful=False,
        )
        # 原地转动使用独立候选集，只采样偏航并检查原足迹绕行范围。
        controller['Align'] = dict(
            plugin='dwb_core::DWBLocalPlanner', trajectory_generator_name='dwb_plugins::StandardTrajectoryGenerator',
            min_vel_x=0., max_vel_x=0., min_vel_y=0., max_vel_y=0., max_vel_theta=yaw_rate,
            min_speed_xy=0., max_speed_xy=0., min_speed_theta=0.,
            acc_lim_x=.74, decel_lim_x=-.74, acc_lim_theta=1.5, decel_lim_theta=-1.5,
            vx_samples=1, vy_samples=1, vtheta_samples=31,
            sim_time=.35, angular_granularity=.01, xy_goal_tolerance=.11, trans_stopped_velocity=.08,
            critics=['ObstacleFootprint', 'RotateToGoal'], RotateToGoal={'scale': 20.},
            publish_evaluation=True, publish_local_plan=True,
        )
    planner = controller['FollowPath']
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
        planner.update(linear_granularity=.05, publish_evaluation=diagnostic_candidates)
    observations = costmap['obstacles']
    observations['marking']['obstacle_max_range'] = depth_range
    observations['clearing']['raytrace_max_range'] = depth_range
    stop = NEAR_STOP_M if dynamic_stop else round(front_stop_m(max(1., speed)), 3)
    half = GUIDED_STOP_HALF_WIDTH_M
    parameters['collision_monitor']['ros__parameters']['front_stop']['points'] = [
        stop, half, stop, -half, -.20, -half, -.20, half,
    ]
    path = output / 'nav2_params.yaml'
    path.write_text(yaml.safe_dump(parameters, sort_keys=False))
    return str(path), planner['sim_time']


def _shutdown_on_exit(process, success_reason=None):
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if success_reason and event.returncode == 0:
            return [EmitEvent(event=Shutdown(reason=success_reason))]
        raise RuntimeError(f'{event.process_name} exited unexpectedly with code {event.returncode}')

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    scene = value('scene')
    reference = value('reference')
    speed = float(value('max_speed'))
    min_speed = .2 if reference == 'visual' else 1.
    if not min_speed <= speed <= 3.:
        raise ValueError(f'max_speed must be within {min_speed:g} to 3 m/s')
    stop = front_stop_m(max(1., speed))
    depth_range = float(value('depth_range')) if value('depth_range') else max(4.5, stop + 1.5)
    if not max(2.5, stop + .30) <= depth_range <= 12.:
        raise ValueError('depth_range must cover the stop region and be at most 12 m')
    dynamic_stop = value('dynamic_stop') == 'true'
    if dynamic_stop and value('hil'):
        raise ValueError('动态净空制动目前只用于本地仿真')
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
    params_file, dwb_horizon = _write_nav2_params(
        share / 'config/nav2_params.yaml', output, speed, depth_range, reference,
        dynamic_stop=dynamic_stop, diagnostic_candidates=value('diagnostic_candidates') == 'true')
    params = [params_file]
    world = value('world') or ('follow_room' if scene in FOLLOW_SCENES else 'track')
    bridge_args = [
        '--world', world, '--scene', scene, '--pace', 'guided', '--nav-speed', str(speed),
        '--depth-range', str(depth_range), '--command-source', 'navigation',
        '--log', str(output / 'simulation.csv'),
    ]
    if value('hil'):
        bridge_args.extend(['--hil', value('hil')])
    manual_person = value('manual_person') == 'true'
    if manual_person:
        if scene not in MANUAL_SCENES or value('person_route'):
            raise ValueError('人物遥控仅支持未指定脚本路线的 follow-open 或 follow-sight')
        bridge_args.append('--manual-person')
    if value('person_route'):
        bridge_args.extend(['--person-route', value('person_route')])
    if value('gimbal_rgb') == 'true' or scene in FOLLOW_SCENES:
        bridge_args.append('--gimbal-rgb')
    show_viewer = value('viewer') == 'true'
    if show_viewer:
        bridge_args.append('--viewer')
    avoidance_args = [
        '--reference', reference, '--pace', 'guided', '--nav-speed', str(speed),
        '--dwb-horizon', str(dwb_horizon), '--log', str(output / 'commands.csv'),
    ]
    if scene == 'box':
        avoidance_args.append('--stop-corridor-clearance')
    if dynamic_stop:
        avoidance_args.append('--dynamic-stop')

    bridge = Node(package=PACKAGE, executable='mujoco_bridge', arguments=bridge_args, output='log')
    processes = [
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
    actions.append(_shutdown_on_exit(bridge, success_reason='MuJoCo 窗口已关闭' if show_viewer else None))
    actions.extend(_shutdown_on_exit(process) for process in processes)
    actions.extend([bridge, *processes])
    if value('rviz') == 'true':
        rviz_config = value('rviz_config') or str(share / 'rviz/avoidance.rviz')
        rviz_env = ({'LIBGL_ALWAYS_SOFTWARE': '1', 'QT_IM_MODULE': 'xim'}
                    if value('rviz_software') == 'true' else {})
        rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
                    parameters=[{'use_sim_time': True}], output='log', additional_env=rviz_env)
        if not manual_person:
            actions.append(_shutdown_on_exit(rviz, success_reason='RViz 窗口已关闭'))
        actions.append(rviz)
    if duration:
        actions.append(TimerAction(period=duration, actions=[EmitEvent(event=Shutdown(reason='Duration reached'))]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='box', choices=SCENES),
        DeclareLaunchArgument('world', default_value='', description='SDK world name or custom MJCF path'),
        DeclareLaunchArgument('person_route', default_value='', description='可选 JSON 人物时序路点'),
        DeclareLaunchArgument('manual_person', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('reference', default_value='external', choices=('fixed', 'external', 'visual')),
        DeclareLaunchArgument('max_speed', default_value='1.30', description='Forward speed limit in m/s'),
        DeclareLaunchArgument('depth_range', default_value='', description='Override depth cutoff in metres'),
        DeclareLaunchArgument('dynamic_stop', default_value='false', choices=BOOLEAN_CHOICES,
                              description='本地仿真的动态净空限速与停车'),
        DeclareLaunchArgument('diagnostic_candidates', default_value='false', choices=BOOLEAN_CHOICES,
                              description='保留高速 DWB 候选评估'),
        DeclareLaunchArgument('hil', default_value='', description='HIL YAML profile or loopback'),
        DeclareLaunchArgument('gimbal_rgb', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('viewer', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('rviz', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('rviz_config', default_value=''),
        DeclareLaunchArgument('rviz_software', default_value='false', choices=BOOLEAN_CHOICES),
        DeclareLaunchArgument('duration', default_value='0', description='Wall time in seconds, 0 runs until stopped'),
        DeclareLaunchArgument('output_dir', default_value='', description='New directory for simulation CSV logs'),
        OpaqueFunction(function=_setup),
    ])
