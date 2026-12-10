"""Original teammate Nav2 coordinator, output tagging only; no navigation math change."""
import argparse,json,signal,time
from pathlib import Path
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rk_cameraman_nav2.avoidance_coordinator import AvoidanceCoordinator
from rk_cameraman_follow_interfaces.msg import CandidateVelocity,MotionReference
from configuration import configure_node,load_profile
from wire import context_msg,context_dict,reference_dict,stamp
class TaggedPublisher:
 def __init__(self,node,ctx):
  self.node=node;self.ctx=ctx;self.seq=0;self.refs={};self.pub=node.create_publisher(CandidateVelocity,'/follow/candidate',8);node.create_subscription(MotionReference,'/follow/accepted_reference',self.reference,16)
 def reference(self,msg):
  r=reference_dict(msg)
  if r['context']==self.ctx:self.refs[r['issued_sim']]=r
  while len(self.refs)>64:self.refs.pop(min(self.refs))
 def publish(self,msg):
  self.seq+=1;r=self.refs.get(self.node.reference_stamp)
  if r is None:return
  row=CandidateVelocity(context=context_msg(self.ctx),sequence=self.seq,request_id=r['id'],reference_stamp=stamp(self.node.reference_stamp),issued_steady_ns=time.monotonic_ns(),goal_active=bool(self.node.goal_active),linear_m_s=msg.linear.x,angular_rad_s=msg.angular.z)
  row.header.stamp=self.node.clock.clock;row.header.frame_id="odom"
  self.pub.publish(row)
def main():
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--context',type=Path,required=True);p.add_argument('--scheme',required=True);p.add_argument('--log',type=Path,required=True);a=p.parse_args(remove_ros_args()[1:]);ctx=json.loads(a.context.read_text());rclpy.init(signal_handler_options=SignalHandlerOptions.NO);end=False
 def stop(*_):nonlocal end;end=True
 signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
 with a.log.open('x') as log:
  node=AvoidanceCoordinator(argparse.Namespace(reference='visual',pace='guided',nav_speed=load_profile(a.config,a.scheme)['max_speed_m_s'],dynamic_stop=False,dwb_horizon=1.7,stop_corridor_clearance=False,timing_mode=load_profile(a.config,a.scheme).get('timing_mode','dual_clock')),log)
  cfg,cid=configure_node(node,a.config,a.scheme);assert cid==ctx['config'];node.destroy_publisher(node.velocity_pub);node.velocity_pub=TaggedPublisher(node,ctx)
  try:
   while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.02)
  finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
