"""One startup profile -> immutable ROS parameters -> reproducible config ID."""
import hashlib,json,math
from pathlib import Path
import yaml
def load_profile(path,scheme=None):
 values=yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
 if scheme is not None:values['scheme']=scheme
 return validate(values)
def validate(v):
 v=dict(v)
 from clock_policy import uses_ros_time
 uses_ros_time(v)
 for flag in ('reference_handoff','lockstep_execution','navigation_reliable'):
  if type(v.get(flag,False)) is not bool:raise ValueError('BOOLEAN_PARAMETER:'+flag)
 if v.get('lockstep_execution',False) and (not uses_ros_time(v) or not v.get('reference_handoff',False)):raise ValueError('LOCKSTEP_REQUIRES_ROS_HANDOFF')
 if v.get('lockstep_execution',False) and not v.get('navigation_reliable',False):raise ValueError('LOCKSTEP_REQUIRES_PAIRED_RELIABLE_POINTS')
 init=v.get('planner_init_timeout_s',5.)
 if type(init) not in (int,float) or not math.isfinite(init) or not 0<init<=60:raise ValueError('PLANNER_INIT_WAIT')
 model_wait=v.get('model_request_timeout_s',20.)
 if type(model_wait) not in (int,float) or not math.isfinite(model_wait) or not 0<model_wait<=60:raise ValueError('MODEL_PROCESS_WAIT')
 run_wait=v.get('simulation_runtime_limit_s',220.)
 if type(run_wait) not in (int,float) or not math.isfinite(run_wait) or not 0<run_wait<=480:raise ValueError('SIMULATION_RUNTIME_LIMIT')
 if 'simulation_runtime_limit_s' in v and not uses_ros_time(v):raise ValueError('SIMULATION_RUNTIME_REQUIRES_ROS_TIME')
 if 'navigation_camera' in v and (not isinstance(v['navigation_camera'],str) or not v['navigation_camera']):raise ValueError('NAVIGATION_CAMERA_PATH')
 if 'navigation_depth_range_m' in v or 'navigation_costmap_size_m' in v:
  depth,size=v.get('navigation_depth_range_m'),v.get('navigation_costmap_size_m')
  if type(depth) not in (int,float) or not math.isfinite(depth) or not .5<=depth<=10:raise ValueError('NAVIGATION_DEPTH_RANGE')
  if type(size) is not int or not 4<=size<=24 or size<2*depth+1:raise ValueError('NAVIGATION_COSTMAP_SIZE')
  if not uses_ros_time(v) or 'simulation_speed_limit_m_s' not in v:raise ValueError('WIDE_NAVIGATION_REQUIRES_EXPLICIT_SIMULATION')
 if 'render_near_m' in v or 'render_far_m' in v:
  near,far=v.get('render_near_m'),v.get('render_far_m')
  if any(type(x) not in (int,float) or not math.isfinite(x) for x in [near,far]) or not 0<near<far:raise ValueError('RENDER_CLIPPING')
 if v.get('reference_handoff',False) and not uses_ros_time(v):raise ValueError('HANDOFF_REQUIRES_ROS_TIME')
 if v['scheme'] not in ['rgb_2d','native_depth']:raise ValueError('SCHEME_NOT_CONNECTED')
 backend=v.get('ranging_backend','native_depth')
 if backend not in ('native_depth','height_prior','learned_depth'):raise ValueError('RANGING_BACKEND')
 if backend!='native_depth' and v['scheme']!='native_depth':raise ValueError('METRIC_BACKEND_REQUIRES_COMMON_3D_GOAL')
 height=v.get('subject_height_prior_m',1.7)
 if type(height) not in (int,float) or not math.isfinite(height) or not .3<=height<=3:raise ValueError('SUBJECT_HEIGHT_PRIOR')
 positive=['observation_sim_ms','observation_wall_ms','reference_sim_ms','reference_wall_ms','execution_lease_ms','candidate_timeout_ms','feedback_timeout_ms','state_sim_ms','clock_timeout_ms','guard_period_ms','native_core_hz','rgb_2d_hz','native_vision_hz','max_speed_m_s','max_yaw_rad_s','stop_speed_m_s','stop_yaw_rad_s','stop_confirm_ms']
 if any(type(v[k]) not in [int,float] or not math.isfinite(v[k]) or v[k]<=0 for k in positive):raise ValueError('POSITIVE_FINITE_PARAMETER')
 if not v['guard_period_ms']<v['execution_lease_ms']<=150 or not v['candidate_timeout_ms']<=150:raise ValueError('EXECUTION_BUDGET')
 platform=v.get('simulation_speed_limit_m_s',.2)
 if type(platform) not in (int,float) or not math.isfinite(platform) or not 0<platform<=2.3:raise ValueError('SIMULATION_PLATFORM_SPEED')
 if 'simulation_speed_limit_m_s' in v and not uses_ros_time(v):raise ValueError('SIMULATION_PLATFORM_REQUIRES_ROS_TIME')
 if not 0<v['max_speed_m_s']<=platform or not 0<v['max_yaw_rad_s']<=.35:raise ValueError('REGISTERED_LOW_SPEED_PLATFORM')
 if any(v[k]!=0 for k in ['odometry_delay_ms','imu_delay_ms','vision_delay_ms']):raise ValueError('NORMAL_CHAIN_NO_EXTRA_TRANSPORT_DELAY')
 if v['scale_metric'] not in ['area','height'] or v['loss_strategy'] not in ['hold','search']:raise ValueError('ALGORITHM_OPTION')
 limit=v.get('simulation_run_limit_s',20.)
 if type(limit) not in (int,float) or not math.isfinite(limit) or not 0<limit<=30:raise ValueError('SIMULATION_RUN_LIMIT')
 if 'simulation_run_limit_s' in v and (not uses_ros_time(v) or 'simulation_speed_limit_m_s' not in v):raise ValueError('EXTENDED_RUN_REQUIRES_EXPLICIT_SIMULATION')
 if not 0<v['target_height_fraction']<1 or not 0<v['stop_sim_s']<v['duration_sim_s']<=limit:raise ValueError('SCENE_BOUND')
 if v['scheme']=='rgb_2d' and v['observation_sim_ms']<=1000/v['rgb_2d_hz']:raise ValueError('FRAME_PERIOD_EXCEEDS_FRESHNESS')
 return v
def config_id(values):return hashlib.sha256(json.dumps(values,sort_keys=True,separators=(',',':')).encode()).hexdigest()
def configure_node(node,path,scheme=None):
 from rcl_interfaces.msg import ParameterDescriptor
 defaults=load_profile(path,scheme);effective={}
 from clock_policy import uses_ros_time
 if uses_ros_time(defaults):
  from rclpy.parameter import Parameter
  result=node.set_parameters([Parameter('use_sim_time',value=True)])
  if not all(r.successful for r in result):raise RuntimeError('ENVIRONMENT_CLOCK_REQUIRED')
 for key,value in defaults.items():effective[key]=node.declare_parameter(key,value,ParameterDescriptor(read_only=True,description='P28 startup-only shared profile')).value
 effective=validate(effective);return effective,config_id(effective)
