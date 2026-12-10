"""Explicit business clock. Monotonic fields remain diagnostic timestamps.

ros_time uses ROS Time nanoseconds for every business deadline.
dual_clock preserves the original simulation plus monotonic contract.
expires_steady_ns=0 means NOT_APPLICABLE in the ROS Time profile only.
The configuration hash separates the contracts; legacy peers reject zero.
"""
def uses_ros_time(cfg):
    mode=cfg.get('timing_mode','dual_clock')
    if mode not in ('dual_clock','ros_time'):raise ValueError('UNSUPPORTED_TIMING_MODE')
    return mode=='ros_time'

def age_valid(now,sampled,budget,future_slack=0):
    return -future_slack<=now-sampled<=budget

def observation_fresh(cfg,source_ros,now_ros,source_steady,now_steady):
    return age_valid(now_ros,source_ros,round(cfg['observation_sim_ms']*1e6)) and (
        uses_ros_time(cfg) or age_valid(now_steady,source_steady,round(cfg['observation_wall_ms']*1e6)))

def deadline_valid(cfg,sim,expires_sim,wall,expires_wall):
    return sim<expires_sim and (uses_ros_time(cfg) or wall<expires_wall)

def business_timer(node,period,callback,cfg):
    from rclpy.clock import Clock,ClockType
    clock=node.get_clock() if uses_ros_time(cfg) else Clock(clock_type=ClockType.STEADY_TIME)
    return node.create_timer(period,callback,clock=clock)
