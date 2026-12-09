"""Explicit engineering-only producer or candidate process. Not a perception algorithm."""
import argparse,copy,json,signal,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath
from rosgraph_msgs.msg import Clock as ClockMessage
ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'src/interfaces/motion-lease'))
from contract import make_request,canonical
class Fixture(Node):
    def __init__(self,ctx,role,case,out):
        super().__init__('engineering_'+role);self.ctx=ctx;self.role=role;self.case=case;self.sim_ns=0;self.seq=0;self.last_sim=-1;self.path_stamp=0;self.active=False;self.delayed=[];self.old=None;self.old_sent=False;self.terminal=False
        self.log=out.open('x');self.req=self.create_publisher(String,'/shooting/motion_request',16);self.nav_pub=self.create_publisher(String,'/motion/nav_candidate',8)
        self.create_subscription(ClockMessage,'/clock',lambda msg:setattr(self,'sim_ns',msg.clock.sec*10**9+msg.clock.nanosec),10)
        self.create_subscription(RosPath,'/avoidance/reference_path',self.path,8)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    def path(self,msg):self.path_stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec;self.active=len(msg.poses)>=2
    def send(self,req,kind):
        self.req.publish(String(data=json.dumps(req)));self.log.write(json.dumps(dict(kind=kind,deliveredMonoNs=time.monotonic_ns(),request=req))+'\n');self.log.flush()
    def tick(self):
        now=time.monotonic_ns();t=self.sim_ns/1e9
        if self.role=='candidate':
            self.seq+=1;row=dict(context=self.ctx,seq=self.seq,monoNs=now,referenceStampNs=self.path_stamp,goalActive=self.active,v=.12 if self.active else 0.,w=0.,source='ENGINEERING_SCRIPT_CANDIDATE_NOT_NAV2')
            self.nav_pub.publish(String(data=json.dumps(row)));return
        ready=[x for x in self.delayed if x[0]<=now];self.delayed=[x for x in self.delayed if x[0]>now]
        for _,req in ready:self.send(req,'DELAYED_ORIGINAL_BYTES')
        if t<2 or self.sim_ns<=self.last_sim:return
        if self.case in ['outage','delayed','out-of-order','duplicate','mutated','normal-stop'] and t>=4:
            if self.case=='normal-stop' and not self.terminal:
                self.seq+=1;ref=dict(sessionId='engineering-core',sequence=self.seq,issuedAt=t,sourceTime=t,validUntil=t+.15)
                self.send(make_request(self.ctx,self.seq,ref,[],self.sim_ns,now,stop=True),'OPERATOR_STOP');self.terminal=True
            return
        self.last_sim=self.sim_ns;self.seq+=1
        ref=dict(sessionId='engineering-core',sequence=self.seq,issuedAt=t,sourceTime=t,validUntil=t+.15)
        req=make_request(self.ctx,self.seq,ref,[[0.,0.,0.],[2.,0.,0.]],self.sim_ns,now)
        if self.case=='delayed' and t>=3.5:self.delayed.append((now+220_000_000,req));return
        self.send(req,'NEW')
        if self.case in ['duplicate','out-of-order'] and 3<=t<3.1:self.send(req,'DUPLICATE_UNCHANGED')
        if self.case=='out-of-order' and self.old is not None and t>=3.2 and not self.old_sent:self.send(self.old,'OLD_SEQUENCE');self.old_sent=True
        if self.case=='mutated' and t>=3.5 and not self.old_sent:
            bad=copy.deepcopy(req);bad['path'][1][0]=3.;self.send(bad,'MUTATED_SAME_ID');self.old_sent=True
        if self.old is None:self.old=copy.deepcopy(req)
    def close(self):self.log.close();self.destroy_node()
def main():
    p=argparse.ArgumentParser();p.add_argument('--context',type=Path,required=True);p.add_argument('--role',choices=['producer','candidate'],required=True);p.add_argument('--case',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Fixture(json.loads(a.context.read_text()),a.role,a.case,a.out);end=False
    a.out.with_suffix('.ready').write_text(json.dumps(dict(role=a.role,context=node.ctx)))
    def stop(*_):nonlocal end;end=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:
        while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.01)
    finally:node.close();rclpy.shutdown()
if __name__=='__main__':main()
