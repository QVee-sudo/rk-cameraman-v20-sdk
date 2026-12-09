"""Tag the original coordinator's output with its actual current reference stamp."""
import argparse,json,signal,time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from rclpy.signals import SignalHandlerOptions
from rk_cameraman_nav2.avoidance_coordinator import AvoidanceCoordinator
class TaggedPublisher:
    def __init__(self,node,ctx):self.node=node;self.ctx=ctx;self.seq=0;self.pub=node.create_publisher(String,'/motion/nav_candidate',8)
    def publish(self,msg):
        self.seq+=1
        row=dict(context=self.ctx,seq=self.seq,monoNs=time.monotonic_ns(),referenceStampNs=self.node.reference_stamp,
            goalActive=bool(self.node.goal_active),goalSerial=self.node.goal_serial,v=msg.linear.x,w=msg.angular.z,
            source='Original AvoidanceCoordinator final velocity; current-intent binding, not a new trajectory proof')
        self.pub.publish(String(data=json.dumps(row)))
def main():
    p=argparse.ArgumentParser();p.add_argument('--context',type=Path,required=True);p.add_argument('--log',type=Path,required=True);a=p.parse_args()
    args=argparse.Namespace(reference='external',pace='guided',nav_speed=.20,stop_corridor_clearance=False)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);end=False
    def stop(*_):nonlocal end;end=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    with a.log.open('x') as log:
        node=AvoidanceCoordinator(args,log);node.destroy_publisher(node.velocity_pub);node.velocity_pub=TaggedPublisher(node,json.loads(a.context.read_text()))
        try:
            while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.02)
        finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
