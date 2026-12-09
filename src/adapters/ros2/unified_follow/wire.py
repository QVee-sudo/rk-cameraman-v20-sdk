"""Lossless typed ROS boundary; dictionaries exist only inside the pure policy."""
import math
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rk_cameraman_follow_interfaces.msg import RunContext,MotionReference,MotionPermit
def stamp(value):return Time(sec=int(value//10**9),nanosec=int(value%10**9))
def nanos(t):return t.sec*10**9+t.nanosec
def context_msg(ctx):return RunContext(session_id=ctx['session'],boot_id=ctx['boot'],epoch=ctx['epoch'],config_id=ctx['config'])
def context_dict(ctx):return dict(session=ctx.session_id,boot=ctx.boot_id,epoch=ctx.epoch,config=ctx.config_id)
def path_msg(points,t):
 p=Path(header=Header(stamp=stamp(t),frame_id='odom'))
 for x,y,yaw in points:
  pose=PoseStamped(header=p.header);pose.pose.position.x=float(x);pose.pose.position.y=float(y);pose.pose.orientation.z=math.sin(yaw/2);pose.pose.orientation.w=math.cos(yaw/2);p.poses.append(pose)
 return p
def reference_msg(r):
 m=MotionReference(header=Header(stamp=stamp(r['issued_sim']),frame_id='odom'),context=context_msg(r['context']),request_id=r['id'],sequence=r['sequence'],action=r['action'],source_stamp=stamp(r['source_sim']),expires_stamp=stamp(r['expires_sim']),source_steady_ns=r['source_wall'],issued_steady_ns=r['issued_wall'],expires_steady_ns=r['expires_wall'],core_session_id=r['core'][0],core_sequence=r['core'][1],core_issued_at=float(r['core'][2]),path=path_msg(r['path'],r['issued_sim']),path_xyyaw=[float(v) for p in r['path'] for v in p],speed_limit_m_s=float(r['speed_limit']),has_gimbal_target=r['has_gimbal'],gimbal_yaw_rad=float(r['gimbal'][0]),gimbal_pitch_rad=float(r['gimbal'][1]),reason=r['reason']);return m
def reference_dict(m):
 flat=list(m.path_xyyaw)
 if len(flat)%3 or len(flat)>768 or len(flat)!=3*len(m.path.poses):raise ValueError('PATH_PAIR_SHAPE')
 points=[flat[i:i+3] for i in range(0,len(flat),3)]
 if m.path.header.frame_id!='odom' or nanos(m.path.header.stamp)!=nanos(m.header.stamp):raise ValueError('PATH_FRAME_STAMP')
 for p,(x,y,yaw) in zip(m.path.poses,points):
  q=p.pose.orientation
  if abs(p.pose.position.x-x)>1e-9 or abs(p.pose.position.y-y)>1e-9 or abs(math.remainder(math.atan2(2*q.w*q.z,1-2*q.z*q.z)-yaw,math.tau))>1e-9:raise ValueError('PATH_GEOMETRY_MISMATCH')
 return dict(context=context_dict(m.context),id=m.request_id,sequence=m.sequence,action=m.action,issued_sim=nanos(m.header.stamp),source_sim=nanos(m.source_stamp),expires_sim=nanos(m.expires_stamp),source_wall=m.source_steady_ns,issued_wall=m.issued_steady_ns,expires_wall=m.expires_steady_ns,core=[m.core_session_id,m.core_sequence,m.core_issued_at],path=points,speed_limit=m.speed_limit_m_s,has_gimbal=m.has_gimbal_target,gimbal=[m.gimbal_yaw_rad,m.gimbal_pitch_rad],reason=m.reason)
def permit_msg(p):
 m=MotionPermit(header=Header(stamp=stamp(p['issued_sim']),frame_id='odom'),context=context_msg(p['context']),command_sequence=p['sequence'],has_reference=p['reference'] is not None,reference_hash=p['reference_hash'],expires_stamp=stamp(p['expires_sim']),issued_steady_ns=p['issued_wall'],expires_steady_ns=p['expires_wall'],linear_m_s=float(p['v']),angular_rad_s=float(p['w']),reason=p['reason'])
 if p['reference'] is not None:m.reference=reference_msg(p['reference'])
 return m
def permit_dict(m):return dict(context=context_dict(m.context),sequence=m.command_sequence,reference=reference_dict(m.reference) if m.has_reference else None,reference_hash=m.reference_hash,issued_sim=nanos(m.header.stamp),expires_sim=nanos(m.expires_stamp),issued_wall=m.issued_steady_ns,expires_wall=m.expires_steady_ns,v=m.linear_m_s,w=m.angular_rad_s,reason=m.reason)
def state_record(m):return dict(seq=m.sequence,sim=nanos(m.header.stamp),wall=m.steady_ns,valid=m.state_valid,v=m.forward_m_s,lateral=m.lateral_m_s,yaw=m.yaw_rate_rad_s)
