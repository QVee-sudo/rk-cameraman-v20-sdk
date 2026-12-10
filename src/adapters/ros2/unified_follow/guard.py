"""Typed ROS guard. ROS transports; this node owns the follow authorization policy."""
import argparse,json,signal,time,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock as RosClock
from nav2_msgs.msg import SpeedLimit
from rk_cameraman_follow_interfaces.msg import MotionReference,MotionPermit,CandidateVelocity,ExecutionFeedback
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from configuration import configure_node
from policy import ReferenceAuthority,StopObserver,digest,ns
from handoff import HandoffAuthority
from clock_policy import uses_ros_time,age_valid,business_timer
from wire import context_msg,context_dict,nanos,stamp,reference_dict,reference_msg,path_msg,permit_msg,state_record
class FollowGuard(Node):
 def __init__(self,args):
  super().__init__('follow_guard');self.cfg,cid=configure_node(self,args.config,args.scheme);self.ctx=json.loads(args.context.read_text());assert self.ctx['config']==cid
  self.authority=(HandoffAuthority(self.ctx,self.cfg) if self.cfg.get('reference_handoff',False) else ReferenceAuthority(self.ctx,self.cfg));self.handoff_event_index=0;self.sim=0;self.clock_wall=None;self.candidate=None;self.pending_candidate=None;self.state=None;self.last_revoked=None;self.path_id=None;self.seq=0;self.feedback_seq=0;self.last_status=None;self.last_status_wall=0;self.stop_observer=StopObserver(self.cfg)
  args.out.mkdir(exist_ok=False);self.log=(args.out/'EVENTS.jsonl').open('x');self.flog=(args.out/'FEEDBACK.jsonl').open('x');(args.out/'CONFIG.json').write_text(json.dumps(dict(id=cid,values=self.cfg,context=self.ctx)))
  self.guard_diagnostic=self.create_publisher(DiagnosticArray,'/follow/guard_diagnostic',16)
  self.paths=self.create_publisher(type(path_msg([],0)),'/avoidance/reference_path',1);self.limits=self.create_publisher(SpeedLimit,'/avoidance/reference_speed_limit',1)
  self.accepted=self.create_publisher(MotionReference,'/follow/accepted_reference',8);self.permits=self.create_publisher(MotionPermit,'/follow/permit',1);self.feedback=self.create_publisher(ExecutionFeedback,'/follow/execution_feedback',16)
  self.create_subscription(RosClock,'/clock',self.clock_message,10);self.create_subscription(MotionReference,'/follow/reference',self.request,8);self.create_subscription(CandidateVelocity,'/follow/candidate',self.nav,8);self.create_subscription(ExecutionFeedback,'/follow/sdk_feedback',self.sdk,16)
  business_timer(self,self.cfg['guard_period_ms']/1000,self.tick,self.cfg);(args.out/'READY.json').write_text(json.dumps(dict(context=self.ctx)))
 def record(self,kind,**data):self.log.write(json.dumps(dict(kind=kind,sim=self.sim,wall=time.monotonic_ns(),**data))+'\n');self.log.flush()
 def clock_message(self,msg):
  value=nanos(msg.clock);self.authority.clock(value);self.sim=value;self.clock_wall=time.monotonic_ns()
  if self.cfg.get('reference_handoff',False):self.tick()
 def request(self,msg):
  try:r=reference_dict(msg)
  except ValueError as e:self.record('REJECTED',reason=str(e));return
  verdict=self.authority.receive(r,self.sim,time.monotonic_ns());self.last_input_id=r['id'] if verdict in ('ACCEPTED','STOP','REVOKED') else getattr(self,'last_input_id','');self.record(verdict,id=r['id'],sequence=r['sequence'],hash=digest(r))
  if verdict=='ACCEPTED':
   self.accepted.publish(reference_msg(r));self.limits.publish(SpeedLimit(header=msg.header,percentage=False,speed_limit=r['speed_limit']));self.paths.publish(msg.path);self.path_id=r['id'];self.last_revoked=None;self.emit('ACCEPTED',r,'VALID_REFERENCE_NOT_EXECUTION')
  elif verdict in ['STOP','REVOKED']:self.revoke(r,verdict)
  if self.cfg.get('reference_handoff',False):self.tick()
 def revoke(self,r,reason):
  if r:self.paths.publish(path_msg([],r['issued_sim']));self.last_revoked=r;self.emit('REVOKED',r,reason)
  self.path_id=None;self.stop_observer=StopObserver(self.cfg)
 def nav(self,msg):
  if context_dict(msg.context)==self.ctx:
   if not self.cfg.get('reference_handoff',False):self.candidate=msg
   elif not msg.goal_active:self.candidate=None;self.pending_candidate=None
   else:self.pending_candidate=msg
   if self.cfg.get('reference_handoff',False):self.tick()
 def sdk(self,msg):
  if context_dict(msg.context)==self.ctx:
   self.state=msg
   if self.cfg.get('reference_handoff',False):self.tick()
 def emit(self,status,r,reason):
  self.feedback_seq+=1;s=self.state
  f=ExecutionFeedback(context=context_msg(self.ctx),issuer='follow-guard',sequence=self.feedback_seq,steady_ns=time.monotonic_ns(),request_id=r['id'],request_sequence=r['sequence'],reference_hash=digest(r),core_session_id=r['core'][0],core_sequence=r['core'][1],core_issued_at=float(r['core'][2]),status=status,reason=reason,qualification='limited-estimated-sdk-feedback')
  f.header.stamp=stamp(self.sim)
  if s:
   for key in ['state_valid','forward_m_s','lateral_m_s','yaw_rate_rad_s','applied_linear_m_s','applied_angular_rad_s']:setattr(f,key,getattr(s,key))
  self.feedback.publish(f);self.flog.write(json.dumps(dict(status=status,id=r['id'],hash=digest(r),sim=self.sim,wall=f.steady_ns,reason=reason))+'\n');self.flog.flush()
 def tick(self):
  wall=time.monotonic_ns();incoming=self.pending_candidate
  if incoming:
   sampled=nanos(incoming.header.stamp)
   if age_valid(self.sim,sampled,ns(self.cfg['candidate_timeout_ms'])) and self.authority.bind(incoming.request_id,nanos(incoming.reference_stamp),self.sim,wall):self.candidate=incoming;self.pending_candidate=None
   elif self.sim-sampled>ns(self.cfg['candidate_timeout_ms']):self.pending_candidate=None
  prior=self.authority.active;r=self.authority.current(self.sim,wall);reason='NO_REFERENCE'
  if not uses_ros_time(self.cfg) and (self.clock_wall is None or wall-self.clock_wall>ns(self.cfg['clock_timeout_ms'])):r=None;self.authority.active=None;reason='CLOCK_STREAM_STALE'
  if prior and not r:self.revoke(prior,'REFERENCE_EXPIRED_OR_CLOCK_FAULT')
  for event in getattr(self.authority,'events',[])[self.handoff_event_index:]:self.record('HANDOFF',event=event)
  self.handoff_event_index=len(getattr(self.authority,'events',[]))
  c=self.candidate;s=self.state;v=w=0.
  match=bool(r and c and c.request_id==r['id'] and nanos(c.reference_stamp)==r['issued_sim'] and c.goal_active and (age_valid(self.sim,nanos(c.header.stamp),ns(self.cfg['candidate_timeout_ms'])) if uses_ros_time(self.cfg) else 0<=wall-c.issued_steady_ns<=ns(self.cfg['candidate_timeout_ms'])))
  state_ok=bool(s and s.state_valid and (uses_ros_time(self.cfg) or 0<=wall-s.steady_ns<=ns(self.cfg['feedback_timeout_ms'])) and -20_000_000<=self.sim-nanos(s.header.stamp)<=ns(self.cfg['state_sim_ms']))
  if match and state_ok:
   v,w=c.linear_m_s,c.angular_rad_s;reason='BOUND_NAVIGATION_COMMAND'
   if not all(math.isfinite(x) for x in [v,w]) or abs(v)>min(r['speed_limit'],self.cfg['max_speed_m_s'])+1e-8 or abs(w)>self.cfg['max_yaw_rad_s']+1e-8:v=w=0.;reason='COMMAND_LIMIT'
  elif r:reason='WAITING_NAVIGATION' if not match else 'SDK_FEEDBACK_INVALID_OR_STALE'
  # Only a new candidate updates short execution permission. It never moves the parent/source deadline.
  end_wall=min(wall+ns(self.cfg['execution_lease_ms']),r['expires_wall'] if r else wall)
  end_sim=min(self.sim+ns(self.cfg['execution_lease_ms']),r['expires_sim'] if r else self.sim)
  if uses_ros_time(self.cfg):
   end_wall=0
   if match:end_sim=min(end_sim,nanos(c.header.stamp)+ns(self.cfg['candidate_timeout_ms']))
  elif match:end_wall=min(end_wall,c.issued_steady_ns+ns(self.cfg['candidate_timeout_ms']))
  bound=r or self.last_revoked
  if r is None and bound and bound['action']==0:bound=None
  self.seq+=1;p=dict(context=self.ctx,sequence=self.seq,reference=bound,reference_hash=digest(bound) if bound else '',issued_sim=self.sim,expires_sim=end_sim,issued_wall=wall,expires_wall=end_wall,v=v,w=w,reason=reason)
  self.permits.publish(permit_msg(p))
  diagnostic=dict(received_reference_id=getattr(self,'last_input_id',''),pending_id=self.authority.pending['id'] if getattr(self.authority,'pending',None) else '',committed_expires=r['expires_sim'] if r else -1,decision_ros=self.sim,active_id=r['id'] if r else '',candidate_id=c.request_id if c else '',candidate_ros=nanos(c.header.stamp) if c else -1,candidate_sequence=c.sequence if c else -1,matched=match,state_ok=state_ok,reason=reason,permit_sequence=self.seq)
  self.guard_diagnostic.publish(DiagnosticArray(header=__import__('std_msgs.msg',fromlist=['Header']).Header(stamp=stamp(self.sim)),status=[DiagnosticStatus(name='follow/guard',values=[KeyValue(key=k,value=str(v)) for k,v in diagnostic.items()])]))
  associated=r or self.last_revoked
  if associated:
   matched_sdk=bool(s and s.request_id==associated['id'] and s.reference_hash==digest(associated))
   if r:status='EXECUTING' if matched_sdk and state_ok and s.reason=='BOUND_NAVIGATION_COMMAND' else 'WAITING_EXECUTION'
   elif not matched_sdk or not state_ok:status='UNKNOWN'
   else:status='STOPPED' if self.stop_observer.update(state_record(s),self.sim,wall) else 'STOPPING'
   signature=(associated['id'],status)
   if signature!=self.last_status or (self.sim-getattr(self,'last_status_sim',0)>=100_000_000 if uses_ros_time(self.cfg) else wall-self.last_status_wall>=100_000_000):self.emit(status,associated,reason);self.last_status=signature;self.last_status_wall=wall;self.last_status_sim=self.sim
 def close(self):
  prior=self.authority.active
  if prior:self.revoke(prior,'GUARD_CLOSE')
  self.authority.active=None;self.tick();self.log.close();self.flog.close();self.destroy_node()
def main():
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--context',type=Path,required=True);p.add_argument('--scheme',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args(remove_ros_args()[1:]);rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=FollowGuard(a);end=False
 def stop(*_):nonlocal end;end=True
 signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
 try:
  while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.01)
 finally:node.close();rclpy.shutdown()
if __name__=='__main__':main()
