"""Typed candidates retain the reference of actual controller action feedback."""
import argparse,json,signal,time
from pathlib import Path
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rk_cameraman_nav2.avoidance_coordinator import AvoidanceCoordinator
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from std_msgs.msg import Header
from rk_cameraman_follow_interfaces.msg import CandidateVelocity,MotionReference
from configuration import configure_node,load_profile
from wire import context_msg,reference_dict,stamp
from handoff import candidate_decision

class TaggedPublisher:
 def __init__(self,node,ctx):
  self.node=node;self.ctx=ctx;self.seq=0;self.refs={};self.last_emitted=None;self.last_diagnostic=None
  self.binding_pub=node.create_publisher(DiagnosticArray,'/follow/navigation_binding',16);self.pub=node.create_publisher(CandidateVelocity,'/follow/candidate',8)
  self.log=(Path(node.trace_out)/'NAV-BINDING.jsonl').open('x');node.create_subscription(MotionReference,'/follow/accepted_reference',self.reference,16)
 def reference(self,msg):
  r=reference_dict(msg)
  if r['context']!=self.ctx:return
  old=self.refs.get(r['issued_sim'])
  if self.node.reference_handoff and old and old['id']!=r['id']:raise RuntimeError('REFERENCE_STAMP_COLLISION')
  self.refs[r['issued_sim']]=r
  while len(self.refs)>64:self.refs.pop(min(self.refs))
 def publish(self,msg):
  if not self.node.reference_handoff:
   self.seq+=1;r=self.refs.get(self.node.reference_stamp)
   if r is None:return
   row=CandidateVelocity(context=context_msg(self.ctx),sequence=self.seq,request_id=r['id'],reference_stamp=stamp(self.node.reference_stamp),issued_steady_ns=time.monotonic_ns(),goal_active=bool(self.node.goal_active),linear_m_s=msg.linear.x,angular_rad_s=msg.angular.z)
   row.header.stamp=self.node.clock.clock;row.header.frame_id='odom';self.pub.publish(row);return
  n=self.node;now=n.clock.clock.sec*10**9+n.clock.clock.nanosec;controller_stamp=getattr(n,'feedback_goal_source_stamp',-1)
  r=self.refs.get(controller_stamp) or self.refs.get(n.reference_stamp)
  if r is None:return
  raw=getattr(n,'raw_received_runtime_ns',-1);filtered=getattr(n,'filtered_received_runtime_ns',-1);first=getattr(n,'feedback_first_runtime_ns',10**30)
  alive=bool(n.goal_active and getattr(n,'controller_feedback_active',False));ordered=bool(r['issued_sim']==controller_stamp and raw>=first and filtered>=raw)
  output=(msg.linear.x,msg.angular.z);safety=n.freshness(n.policy_now()).value
  decision=candidate_decision(controller_active=alive,reference_active=n.reference.valid,qualified_order=ordered,output=output,filtered=n.filtered_velocity,safety_state=safety)
  candidate_stamp=getattr(n,'filtered_received_ros_ns',-1) if decision=='QUALIFIED' else now
  key=(decision,r['id'],raw,filtered,first,*output)
  emit=decision!='WAIT' and key!=self.last_emitted
  if emit:
   self.last_emitted=key;self.seq+=1
   row=CandidateVelocity(context=context_msg(self.ctx),sequence=self.seq,request_id=r['id'],reference_stamp=stamp(r['issued_sim']),issued_steady_ns=time.monotonic_ns(),goal_active=decision=='QUALIFIED',linear_m_s=output[0] if decision=='QUALIFIED' else 0.,angular_rad_s=output[1] if decision=='QUALIFIED' else 0.)
   row.header.stamp=stamp(candidate_stamp);row.header.frame_id='odom';self.pub.publish(row)
  binding=dict(request_id=r['id'],source_ready=decision=='QUALIFIED',decision=decision,emitted=emit,controller_reference_ros=controller_stamp,offered_reference_ros=n.reference_stamp,controller_serial=getattr(n,'feedback_goal_serial',-1),submitted_serial=n.goal_serial,controller_active=alive,raw_runtime=raw,filtered_runtime=filtered,first_goal_feedback_runtime=first,candidate_ros=candidate_stamp,candidate_sequence=self.seq,ros_time=now/1e9)
  diagnostic_key=(now,key,n.reference_stamp,alive)
  if diagnostic_key!=self.last_diagnostic:
   self.last_diagnostic=diagnostic_key;self.binding_pub.publish(DiagnosticArray(header=Header(stamp=stamp(now)),status=[DiagnosticStatus(name='follow/navigation-binding',values=[KeyValue(key=k,value=str(v)) for k,v in binding.items()])]))
   self.log.write(json.dumps(binding)+'\n');self.log.flush()

def main():
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--context',type=Path,required=True);p.add_argument('--scheme',required=True);p.add_argument('--log',type=Path,required=True);a=p.parse_args(remove_ros_args()[1:]);ctx=json.loads(a.context.read_text());rclpy.init(signal_handler_options=SignalHandlerOptions.NO);end=False
 def stop(*_):nonlocal end;end=True
 signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
 with a.log.open('x') as log:
  node=AvoidanceCoordinator(argparse.Namespace(reference='visual',pace='guided',nav_speed=load_profile(a.config,a.scheme)['max_speed_m_s'],dynamic_stop=False,dwb_horizon=1.7,stop_corridor_clearance=False,timing_mode=load_profile(a.config,a.scheme).get('timing_mode','dual_clock'),reference_handoff=load_profile(a.config,a.scheme).get('reference_handoff',False),lockstep_execution=load_profile(a.config,a.scheme).get('lockstep_execution',False),navigation_reliable=load_profile(a.config,a.scheme).get('navigation_reliable',False)),log)
  node.trace_out=a.log.parent
  if node.lockstep_navigation:
   from tf2_msgs.msg import TFMessage
   def measured_tf(msg):
    for t in msg.transforms:node.tf_buffer.set_transform(t,'follow-measured-tf-topic')
    node.tick()
   node.create_subscription(TFMessage,'/tf',measured_tf,100)
  cfg,cid=configure_node(node,a.config,a.scheme);assert cid==ctx['config'];node.destroy_publisher(node.velocity_pub);node.velocity_pub=TaggedPublisher(node,ctx)
  try:
   while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.02)
  finally:node.velocity_pub.log.close();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
