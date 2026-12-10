"""Explicit simulator sensing/map horizons; original navigation math is retained."""
from copy import deepcopy


def parameters_for_profile(base,cfg):
    from rk_cameraman_nav2.velocity_safety import CONTROLLER_SPEED_TOPIC,front_stop_m,GUIDED_STOP_HALF_WIDTH_M
    params=deepcopy(base);controller=params['controller_server']['ros__parameters'];follow=controller['FollowPath']
    follow.update(max_vel_x=cfg['max_speed_m_s'],max_speed_xy=cfg['max_speed_m_s'],max_vel_theta=cfg['max_yaw_rad_s']);controller['speed_limit_topic']=CONTROLLER_SPEED_TOPIC
    depth_range=cfg.get('navigation_depth_range_m',2.5);proof=dict(explicitWideHorizon='navigation_depth_range_m' in cfg,depthRangeM=depth_range)
    if not proof['explicitWideHorizon']:return params,proof
    size=cfg['navigation_costmap_size_m'];cm=params['local_costmap']['local_costmap']['ros__parameters'];cm.update(width=size,height=size)
    cm['obstacles']['marking']['obstacle_max_range']=depth_range;cm['obstacles']['clearing']['raytrace_max_range']=depth_range
    follow['forward_prune_distance']=max(follow.get('forward_prune_distance',2.),cfg['max_speed_m_s']*follow['sim_time'])
    stop=params['collision_monitor']['ros__parameters']['front_stop'];old=stop['points'];distance=max(max(old[::2]),front_stop_m(cfg['max_speed_m_s']));half_width=max(max(abs(y) for y in old[1::2]),GUIDED_STOP_HALF_WIDTH_M)
    if depth_range<max(distance,follow['forward_prune_distance'])+.5:raise ValueError('SENSOR_RANGE_DOES_NOT_COVER_NAVIGATION_HORIZON')
    stop['points']=[distance,half_width,distance,-half_width,0.,-half_width,0.,half_width]
    proof.update(costmapSizeM=size,forwardPruneM=follow['forward_prune_distance'],frontStopM=distance,stopHalfWidthM=half_width,unknownSpacePreserved=cm['track_unknown_space'])
    return params,proof
