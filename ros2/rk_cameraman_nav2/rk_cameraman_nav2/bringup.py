"""仿真联调和独立导航共用的启动参数与节点定义。"""

from copy import deepcopy
import math
from pathlib import Path
from tempfile import mkdtemp

from ament_index_python.packages import get_package_share_path
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
import yaml

from .velocity_safety import (FOLLOW_ARC_SPEED_M_S, NAV_LINEAR_ACCEL_M_S2, NEAR_STOP_M, ROTATION_FILTER_TOPIC,
                             ROTATION_STOP_RADIUS_M, braking_half_width_m, command_limits, obstacle_lookahead_m)


PACKAGE = 'rk_cameraman_nav2'


def navigation_limits(speed_arg, depth_arg, *, reference='external'):
    speed = float(speed_arg)
    min_speed = .2 if reference in ('visual', 'external_limited') else 1.
    # 外部跟随联调可接收额定速度内的更快参考，实发速度仍由制动包络裁决。
    max_speed = 3.6 if reference == 'external_limited' else 3.
    if not min_speed <= speed <= max_speed:
        raise ValueError(f'max_speed must be within {min_speed:g} to {max_speed:g} m/s')
    lookahead = obstacle_lookahead_m(max(1., speed))
    depth_range = float(depth_arg) if depth_arg else max(4.5, lookahead+1.5)
    if not max(2.5, lookahead+.30) <= depth_range <= 12.:
        raise ValueError('depth_range must cover the observation lookahead and be at most 12 m')
    return speed, depth_range


def log_directory(value):
    if not value:
        return Path(mkdtemp(prefix='v20-nav2-'))
    path = Path(value).resolve()
    path.mkdir(parents=True, exist_ok=False)
    return path


def write_parameters(template, output, speed, depth_range, reference='external', *, diagnostic_candidates=False,
                     yaw_limit=None):
    parameters = yaml.safe_load(template.read_text())
    speed, yaw_rate = command_limits('guided', speed, yaw_limit=yaw_limit)
    controller = parameters['controller_server']['ros__parameters']
    controller['controller_plugins'].append('Align')
    controller['goal_checker_plugins'].append('alignment_checker')
    # 对正目标随轮轴更新，留出相邻导航周期之间的余速位移。
    alignment_xy_tolerance = .24
    controller['alignment_checker'] = dict(
        plugin='nav2_controller::SimpleGoalChecker', xy_goal_tolerance=alignment_xy_tolerance,
        yaw_goal_tolerance=.06, stateful=False,
    )
    # 原地转动使用独立候选集，只采样偏航并检查原足迹绕行范围。
    controller['Align'] = dict(
        plugin='dwb_core::DWBLocalPlanner', trajectory_generator_name='dwb_plugins::StandardTrajectoryGenerator',
        min_vel_x=0., max_vel_x=0., min_vel_y=0., max_vel_y=0., max_vel_theta=yaw_rate,
        min_speed_xy=0., max_speed_xy=0., min_speed_theta=0.,
        acc_lim_x=NAV_LINEAR_ACCEL_M_S2, decel_lim_x=-NAV_LINEAR_ACCEL_M_S2,
        acc_lim_theta=1.5, decel_lim_theta=-1.5,
        vx_samples=1, vy_samples=1, vtheta_samples=31,
        sim_time=.35, discretize_by_time=True, time_granularity=.05,
        xy_goal_tolerance=alignment_xy_tolerance, trans_stopped_velocity=.08,
        critics=['ObstacleFootprint', 'RotateToGoal'], RotateToGoal={'scale': 20.},
        publish_evaluation=True, publish_local_plan=True,
    )
    planner = controller['FollowPath']
    planner.update(
        max_vel_x=speed, max_speed_xy=speed, max_vel_theta=yaw_rate,
        acc_lim_x=NAV_LINEAR_ACCEL_M_S2, decel_lim_x=-NAV_LINEAR_ACCEL_M_S2, vx_samples=11,
        forward_prune_distance=round(speed * planner['sim_time'] + .80, 2),
    )
    costmap = parameters['local_costmap']['local_costmap']['ros__parameters']
    extent = math.ceil(2 * depth_range + 1.)
    costmap.update(width=extent, height=extent)
    if speed > 1.45:
        costmap['resolution'] = .10
        planner.update(linear_granularity=.05, publish_evaluation=diagnostic_candidates)
    if reference == 'external_limited':
        # 已用固定圆弧和营地回放验证的贴线项。原地对正保留自己的代价项。
        planner['critics'].insert(2, 'PathAlign')
        planner['PathAlign'] = dict(scale=28., forward_point_distance=.10)
        arc_speed = min(speed, FOLLOW_ARC_SPEED_M_S)
        controller['controller_plugins'].append('FollowArc')
        controller['FollowArc'] = deepcopy(planner)
        controller['FollowArc'].update(max_vel_x=arc_speed, max_speed_xy=arc_speed,
                                       vtheta_samples=25,
                                       forward_prune_distance=round(arc_speed*planner['sim_time']+.80, 2))
    observations = costmap['obstacles']
    observations['marking']['obstacle_max_range'] = depth_range
    observations['clearing']['raytrace_max_range'] = depth_range
    half = braking_half_width_m(speed)
    monitor = parameters['collision_monitor']['ros__parameters']
    monitor['front_stop']['points'] = [
        NEAR_STOP_M, half, NEAR_STOP_M, -half, -.20, -half, -.20, half,
    ]
    rotation = deepcopy({name: value for name, value in monitor.items() if name != 'front_stop'})
    rotation.update(cmd_vel_out_topic=ROTATION_FILTER_TOPIC, polygons=['rotation_stop'], rotation_stop=dict(
        type='circle', action_type='stop', max_points=0, radius=ROTATION_STOP_RADIUS_M,
    ))
    parameters['rotation_collision_monitor'] = {'ros__parameters': rotation}
    path = output / 'nav2_params.yaml'
    path.write_text(yaml.safe_dump(parameters, sort_keys=False))
    return str(path), planner['sim_time']


def navigation_nodes(output, speed, depth_range, *, reference='external', diagnostic_candidates=False,
                     yaw_limit=None):
    template = get_package_share_path(PACKAGE) / 'config/nav2_params.yaml'
    path, horizon = write_parameters(template, output, speed, depth_range, reference,
                                     diagnostic_candidates=diagnostic_candidates, yaw_limit=yaw_limit)
    parameters = [path]
    args = ['--reference', reference, '--pace', 'guided', '--nav-speed', str(speed),
            '--dwb-horizon', str(horizon), '--log', str(output / 'commands.csv')]
    if yaw_limit is not None:
        args.extend(['--nav-yaw', str(yaw_limit)])
    return [
        Node(package=PACKAGE, executable='avoidance_coordinator', arguments=args, output='log'),
        Node(package='nav2_controller', executable='controller_server', parameters=parameters, output='log',
             remappings=[('cmd_vel', '/avoidance/cmd_vel_raw')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', parameters=parameters, output='log'),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='rotation_collision_monitor',
             parameters=parameters, output='log'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', parameters=parameters, output='log'),
    ]


def rviz_node(config='', *, software=False):
    config = config or str(get_package_share_path(PACKAGE) / 'rviz/avoidance.rviz')
    environment = {'LIBGL_ALWAYS_SOFTWARE': '1', 'QT_IM_MODULE': 'xim'} if software else {}
    return Node(package='rviz2', executable='rviz2', arguments=['-d', config],
                parameters=[{'use_sim_time': True}], output='log', additional_env=environment)


def shutdown_on_exit(process, success_reason=None):
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if success_reason and event.returncode == 0:
            return [EmitEvent(event=Shutdown(reason=success_reason))]
        raise RuntimeError(f'{event.process_name} exited unexpectedly with code {event.returncode}')

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))
