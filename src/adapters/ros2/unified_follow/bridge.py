"""Single SDK write point, typed state/capture feedback, independent final gate."""
import json,time
from depth_delivery import deliver_depth
from dataclasses import replace
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,JointState,Image,CameraInfo
from std_msgs.msg import Header
from rk_cameraman_nav2.mujoco_bridge import MuJoCoBridge
from rk_cameraman_follow_interfaces.msg import StateSample,CaptureSample,MotionPermit,ExecutionFeedback
from configuration import configure_node
from policy import FinalGate,StopObserver,digest
from clock_policy import uses_ros_time,deadline_valid
from wire import context_msg,context_dict,stamp,permit_dict
from geometry import public_robot
class UnifiedBridge(MuJoCoBridge):
 def __init__(self,sim,ctx,cfg_path,scheme,out):
  self.ctx=ctx;self.ignored_legacy=0;super().__init__(sim,gimbal_rgb=True)
  self.cfg,cid=configure_node(self,cfg_path,scheme);assert cid==ctx['config'];self.odom_stride=1 if self.cfg.get('lockstep_execution',False) else self.odom_stride;self.gate=FinalGate(ctx,self.cfg);self.stop=StopObserver(self.cfg);self.last_request_id=None;self.seq=0;self.capture_seq=0
  self.state_pub=self.create_publisher(StateSample,'/follow/state',32);self.capture_pub=self.create_publisher(CaptureSample,'/follow/capture',2);self.feedback_pub=self.create_publisher(ExecutionFeedback,'/follow/sdk_feedback',16);self.create_subscription(MotionPermit,'/follow/permit',self.permit,8)
  self.audit=(out/'SDK-GATE.jsonl').open('x');self.last_feedback=None;self.last_record=None;self.last_state=None
  self.depth_delivery_log=(out/'DEPTH-DELIVERY.jsonl').open('x')
 def receive_velocity(self,msg):self.ignored_legacy+=1
 def receive_gimbal(self,msg):self.ignored_legacy+=1
 def permit(self,msg):
  try:
   p=permit_dict(msg);accepted=self.gate.receive(p,round(self.sim.time_s*1e9),time.monotonic_ns());self.last_permission_received=dict(accepted=bool(accepted),issued_sim=p['issued_sim'],sequence=p['sequence'],id=p['reference']['id'] if p['reference'] else '',v=p['v'],w=p['w'],reason=p['reason'])
  except (ValueError,KeyError,TypeError):pass
 def state_sample(self,observation,extrinsics):
  dto=public_robot(observation,extrinsics);od=observation.odometry;t=round(observation.time_s*1e9);header=Header(stamp=stamp(t),frame_id='odom')
  m=StateSample(header=header,context=context_msg(self.ctx),sequence=self.seq,steady_ns=time.monotonic_ns(),valid=bool(observation.odometry_valid and not observation.guards),guards=list(observation.guards),odom_from_optical=np.asarray(dto['T_odom_from_optical']).reshape(-1).tolist(),core_camera_yaw=dto['self']['camera']['yaw'],core_camera_pitch=dto['self']['camera']['pitch'])
  m.odometry=Odometry(header=header,child_frame_id='base_footprint');m.odometry.pose.pose.position.x=od.x_m;m.odometry.pose.pose.position.y=od.y_m;m.odometry.pose.pose.orientation.z=float(np.sin(od.yaw_rad/2));m.odometry.pose.pose.orientation.w=float(np.cos(od.yaw_rad/2));m.odometry.twist.twist.linear.x=od.forward_speed_m_s;m.odometry.twist.twist.linear.y=od.left_speed_m_s;m.odometry.twist.twist.angular.z=od.yaw_rate_rad_s
  m.imu=Imu(header=Header(stamp=header.stamp,frame_id='base_link'))
  for axis,v in zip(['x','y','z'],observation.imu.specific_force_m_s2):setattr(m.imu.linear_acceleration,axis,float(v))
  for axis,v in zip(['x','y','z'],observation.imu.angular_velocity_rad_s):setattr(m.imu.angular_velocity,axis,float(v))
  m.joints=JointState(header=header,name=[j.name for j in observation.joints],position=[j.position_rad for j in observation.joints],velocity=[j.velocity_rad_s for j in observation.joints])
  for axis in ['x','y','z']:setattr(m.core_camera_position,axis,float(dto['self']['camera'][axis]))
  return m
 def step(self):
  before=self.sim.observation;sim_ns=round(self.sim.time_s*1e9);wall=time.monotonic_ns();v,w,gimbal=self.gate.output(sim_ns,wall,bool(before.odometry_valid and not before.guards));joints={j.name:j.position_rad for j in before.joints}
  yaw,pitch=gimbal if gimbal is not None else (joints['gimbal_yaw_joint'],joints['gimbal_pitch_joint'])
  self.gimbal_target=None;self.command=replace(self.command,speed_m_s=v,yaw_rate_rad_s=w,gimbal_yaw_rad=yaw,gimbal_pitch_rad=pitch);self.last_command=self.sim.time_s if uses_ros_time(self.cfg) else time.monotonic()
  observation=super().step();self.seq+=1;od=observation.odometry;r=self.gate.last;valid=bool(observation.odometry_valid and not observation.guards);t=round(observation.time_s*1e9);now=time.monotonic_ns()
  self.last_state=self.state_sample(observation,self.sim._camera._extrinsics(observation.joints));self.state_pub.publish(self.last_state)
  if r and r['id']!=self.last_request_id:self.last_request_id=r['id'];self.stop=StopObserver(self.cfg)
  active=self.gate.authority.current(sim_ns,wall) is not None and self.gate.permit and deadline_valid(self.cfg,sim_ns,self.gate.permit['expires_sim'],wall,self.gate.permit['expires_wall'])
  state=dict(seq=self.seq,sim=t,wall=now,valid=valid,v=od.forward_speed_m_s,lateral=od.left_speed_m_s,yaw=od.yaw_rate_rad_s)
  status=('EXECUTING' if self.gate.reason=='BOUND_NAVIGATION_COMMAND' else 'WAITING_EXECUTION') if active else ('UNKNOWN' if not valid else ('STOPPED' if self.stop.update(state,t,now) else 'STOPPING')) if r else 'IDLE'
  f=ExecutionFeedback(header=Header(stamp=stamp(t),frame_id='odom'),context=context_msg(self.ctx),issuer='sdk-final-gate',sequence=self.seq,steady_ns=now,status=status,reason=self.gate.reason,state_valid=valid,forward_m_s=od.forward_speed_m_s,lateral_m_s=od.left_speed_m_s,yaw_rate_rad_s=od.yaw_rate_rad_s,applied_linear_m_s=observation.command.speed_m_s,applied_angular_rad_s=observation.command.yaw_rate_rad_s,decision_stamp=stamp(sim_ns),decision_steady_ns=wall,qualification='SDK-applied-plus-estimated-state-not-physical-proof')
  if r:
   f.request_id=r['id'];f.request_sequence=r['sequence'];f.reference_hash=digest(r);f.core_session_id=r['core'][0];f.core_sequence=r['core'][1];f.core_issued_at=float(r['core'][2]);f.reference_expires_stamp=stamp(r['expires_sim']);f.reference_expires_steady_ns=r['expires_wall']
  if self.gate.permit:f.permit_expires_steady_ns=self.gate.permit['expires_wall']
  self.feedback_pub.publish(f);self.last_feedback=f
  row=dict(context=self.ctx,sim=t,wall=now,decision_sim=sim_ns,decision_wall=wall,request_id=f.request_id,reference_hash=f.reference_hash,reference=r,permit=self.gate.permit,command_v=f.applied_linear_m_s,command_w=f.applied_angular_rad_s,estimated_v=f.forward_m_s,lateral_v=f.lateral_m_s,yaw_rate=f.yaw_rate_rad_s,state_valid=valid,status=status,reason=self.gate.reason)
  self.audit.write(json.dumps(row)+'\n');self.last_record=row;return observation
 def publish_capture(self,frame):
  self.capture_seq+=1;t=round(frame.time_s*1e9);header=Header(stamp=stamp(t),frame_id='gimbal_rgb_optical');rgb=np.asarray(frame.rgb,dtype=np.uint8);near=float(self.sim._backend.model.stat.extent*self.sim._backend.model.vis.map.znear);far=float(self.sim._backend.model.stat.extent*self.sim._backend.model.vis.map.zfar);depth,proof=deliver_depth(frame.depth_m,near,far);h,w=depth.shape
  self.depth_delivery_log.write(json.dumps(dict(capture_id=self.capture_seq,rosTimeS=frame.time_s,encoding='32FC1',invalidValue='NaN',**proof))+'\n');self.depth_delivery_log.flush()
  state=self.state_sample(self.sim.observation,frame.base_from_optical);assert state.header.stamp==header.stamp
  m=CaptureSample(header=header,context=context_msg(self.ctx),capture_id=self.capture_seq,captured_steady_ns=time.monotonic_ns(),
   rgb=Image(header=header,height=h,width=w,encoding='rgb8',step=3*w,data=rgb.tobytes()),depth=Image(header=header,height=h,width=w,encoding='32FC1',step=4*w,data=depth.tobytes()),camera_info=CameraInfo(header=header,width=w,height=h,k=frame.intrinsics.reshape(-1).tolist()),state=state)
  self.capture_pub.publish(m);return m
 def close(self):self.audit.close();self.depth_delivery_log.close()
