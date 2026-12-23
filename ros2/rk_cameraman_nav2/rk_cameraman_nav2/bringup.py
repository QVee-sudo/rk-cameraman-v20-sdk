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

from .velocity_safety import (
    _STOP_ENVELOPE, NAV_LATERAL_ACCEL_M_S2, NAV_LINEAR_ACCEL_M_S2,
    NEAR_STOP_M, PASSAGE_FILTER_TOPIC, PASSAGE_HALF_WIDTH_M, ROTATION_FILTER_TOPIC,
    ROTATION_STOP_RADIUS_M, SPIN_TRANSITION_YAW_RAD_S, braking_half_width_m, command_limits,
    obstacle_lookahead_m,
)


PACKAGE = 'rk_cameraman_nav2'
TRAJECTORY_GENERATOR = 'rk_cameraman_dwb_critics::LateralAwareTrajectoryGenerator'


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


def prediction_horizon():
    """向参考路径发布方提供常规行驶的预测时域，单位秒。"""
    template = get_package_share_path(PACKAGE) / 'config' / 'nav2_params.yaml'
    params = yaml.safe_load(template.read_text())['controller_server']['ros__parameters']
    return params['FollowPath']['sim_time']


def log_directory(value):
    if not value:
        return Path(mkdtemp(prefix='v20-nav2-'))
    path = Path(value).resolve()
    path.mkdir(parents=True, exist_ok=False)
    return path


def write_parameters(template, output, speed, depth_range, reference='external', *, diagnostic_candidates=False,
                     yaw_limit=None, namespace='', rk3588=False):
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
        plugin='dwb_core::DWBLocalPlanner', trajectory_generator_name=TRAJECTORY_GENERATOR,
        min_vel_x=0., max_vel_x=0., min_vel_y=0., max_vel_y=0., max_vel_theta=yaw_rate,
        min_speed_xy=0., max_speed_xy=0., min_speed_theta=0.,
        acc_lim_x=NAV_LINEAR_ACCEL_M_S2, decel_lim_x=-NAV_LINEAR_ACCEL_M_S2,
        # 0.35 秒候选窗口内可采到额定 0.8 rad/s，底盘仍遵循自身偏航加速度。
        acc_lim_theta=2.4, decel_lim_theta=-2.4,
        lateral_acceleration_limit=NAV_LATERAL_ACCEL_M_S2,
        spin_transition_yaw_rate=SPIN_TRANSITION_YAW_RAD_S,
        vx_samples=1, vy_samples=1, vtheta_samples=31,
        sim_time=.35, discretize_by_time=True, time_granularity=.05,
        xy_goal_tolerance=alignment_xy_tolerance, trans_stopped_velocity=.08,
        # 原地对正只有偏航自由度。足迹照常淘汰碰撞和未知格，合法候选以转向为主。
        # 权重须大于零，否则 DWB 会跳过这个判据。0.10 m 栅格上软代价最多约 0.25 分。
        critics=['ObstacleFootprint', 'RotateToGoal'], ObstacleFootprint={'scale': .01},
        RotateToGoal={'scale': 20.},
        publish_evaluation=True, publish_local_plan=True,
    )
    planner = controller['FollowPath']
    planner.update(
        trajectory_generator_name=TRAJECTORY_GENERATOR, lateral_acceleration_limit=NAV_LATERAL_ACCEL_M_S2,
        spin_transition_yaw_rate=SPIN_TRANSITION_YAW_RAD_S,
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
        planner['vtheta_samples'] = 17
        # 细分有限制动余量内的可行速度，不改变加减速边界。
        planner['vx_samples'] = 21
    observations = costmap['obstacles']
    # Nav2 的代价地图运行于 local_costmap 子命名空间。
    # 用机器人命名空间解析点云名，避免订阅到 local_costmap/navigation 下。
    prefix = namespace.strip('/')
    for source in ('marking', 'clearing'):
        topic = observations[source]['topic']
        if not topic.startswith('/'):
            observations[source]['topic'] = '/' + '/'.join(filter(None, (prefix, topic)))
    observations['marking']['obstacle_max_range'] = depth_range
    observations['clearing']['raytrace_max_range'] = depth_range
    half = braking_half_width_m(speed)
    monitor = parameters['collision_monitor']['ros__parameters']
    monitor['front_stop']['points'] = [
        NEAR_STOP_M, half, NEAR_STOP_M, -half, -.20, -half, -.20, half,
    ]
    # Humble 只支持静态多边形。窄道、常规前进和原地转动并行读取同一帧，
    # 每条原始速度只使用一个对应的监督回执，不串联、不在拦停后择优切换。
    passage = deepcopy(monitor)
    passage['cmd_vel_out_topic'] = PASSAGE_FILTER_TOPIC
    passage['front_stop']['polygon_pub_topic'] = 'navigation/passage_stop_polygon'
    narrow = PASSAGE_HALF_WIDTH_M
    passage['front_stop']['points'] = [NEAR_STOP_M, narrow, NEAR_STOP_M, -narrow, -.20, -narrow, -.20, narrow]
    parameters['passage_collision_monitor'] = {'ros__parameters': passage}
    parameters['lifecycle_manager']['ros__parameters']['node_names'].insert(1, 'passage_collision_monitor')
    rotation = deepcopy({name: value for name, value in monitor.items() if name != 'front_stop'})
    rotation.update(cmd_vel_out_topic=ROTATION_FILTER_TOPIC, polygons=['rotation_stop'], rotation_stop=dict(
        type='circle', action_type='stop', max_points=0, radius=ROTATION_STOP_RADIUS_M,
    ))
    parameters['rotation_collision_monitor'] = {'ros__parameters': rotation}
    # 复用制动延迟专项中已实测的 5.90 m 试验参数，原地余动沿用原表。
    measured_distances = {2.50: 5.20, 2.80: 5.60, 3.00: 5.90, 3.15: 6.45}
    planner['critics'].insert(1, 'Braking')
    planner['Braking'] = {
        'class': 'rk_cameraman_dwb_critics::BrakingCritic',
        'speeds_m_s': [float(speed) for speed, _ in _STOP_ENVELOPE],
        'distances_m': [float(measured_distances.get(speed, distance)) for speed, distance in _STOP_ENVELOPE],
        'preview_s': .15,
    }
    if reference == 'external_limited':
        planner['critics'][2:2] = ['VisualTracking', 'PathCurvature', 'FollowSpeed']
        planner['VisualTracking'] = {'class': 'rk_cameraman_dwb_critics::VisualTrackingCritic', 'scale': 1.}
        planner['PathCurvature'] = {
            'class': 'rk_cameraman_dwb_critics::PathCurvatureCritic',
            'scale': 20.,
        }
        planner['FollowSpeed'] = {
            'class': 'rk_cameraman_dwb_critics::FollowSpeedCritic',
            'scale': 6.,
        }
    if rk3588:
        planner['plugin'] = controller['Align']['plugin'] = 'rk_cameraman_dwb_critics::LocalPlanner'
        # 与板端 Humble 版本一同验证的四邻域距离场和轮廓快速检查。
        for name in ('PathDist', 'PathAlign', 'GoalDist', 'GoalAlign', 'ObstacleFootprint'):
            plugin = 'Footprint' if name == 'ObstacleFootprint' else name
            planner.setdefault(name, {})['class'] = f'rk_cameraman_dwb_critics::{plugin}Critic'
        parameters['local_costmap']['local_costmap']['ros__parameters']['resolution'] = .05
    path = output / 'nav2_params.yaml'
    path.write_text(yaml.safe_dump(parameters, sort_keys=False))
    return str(path), planner['sim_time']


def navigation_nodes(output, speed, depth_range, *, reference='external', diagnostic_candidates=False,
                     yaw_limit=None, namespace='', rk3588=False, visual_lockstep=False):
    template = get_package_share_path(PACKAGE) / 'config/nav2_params.yaml'
    path, horizon = write_parameters(template, output, speed, depth_range, reference,
                                     diagnostic_candidates=diagnostic_candidates, yaw_limit=yaw_limit, namespace=namespace,
                                     rk3588=rk3588)
    scheduler = {'prefix': 'taskset -c 4-7'} if rk3588 else {}
    parameters = [path]
    args = ['--reference', reference, '--pace', 'guided', '--nav-speed', str(speed),
            '--dwb-horizon', str(horizon), '--log', str(output / 'commands.csv')]
    if visual_lockstep:
        args.append('--visual-lockstep')
    if yaw_limit is not None:
        args.extend(['--nav-yaw', str(yaw_limit)])
    return [
        Node(package=PACKAGE, executable='local_navigation', arguments=args, **scheduler, output='log'),
        Node(package='nav2_controller', executable='controller_server', parameters=parameters, **scheduler, output='log',
             remappings=[('cmd_vel', 'navigation/cmd_vel_raw')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', parameters=parameters, output='log'),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='rotation_collision_monitor',
             parameters=parameters, output='log'),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='passage_collision_monitor',
             parameters=parameters, output='log'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', parameters=parameters, output='log'),
    ]


def rviz_node(config='', *, software=False):
    config = config or str(get_package_share_path(PACKAGE) / 'rviz/navigation.rviz')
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
