"""Independent ROS lease guard. Final SDK gate also enforces original deadlines."""
import argparse,copy,json,math,signal,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from rk_cameraman_nav2.depth_projection import stamp
ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'src/interfaces/motion-lease'))
from contract import LeaseAuthority,StopObserver,digest

class LeaseGuard(Node):
    def __init__(self,ctx,out):
        super().__init__('motion_lease_guard');self.ctx=ctx;self.authority=LeaseAuthority(ctx);self.sim_ns=0;self.last_clock_mono=None
        self.candidate=None;self.candidate_at=0;self.state=None;self.command_seq=0;self.feedback_seq=0;self.last_path=None;self.last_revoked=None
        self.stop_observer=StopObserver();self.last_feedback_signature=None;self.last_feedback_at=0;self.has_executed=False
        out.mkdir(parents=True,exist_ok=False);self.events=(out/'EVENTS.jsonl').open('x');self.feedback_log=(out/'FEEDBACK.jsonl').open('x')
        self.path_pub=self.create_publisher(RosPath,'/avoidance/reference_path',1)
        self.permit_pub=self.create_publisher(String,'/motion/authorized_command',1)
        self.feedback_pub=self.create_publisher(String,'/motion/feedback',16)
        self.create_subscription(ClockMessage,'/clock',self.clock_message,10)
        self.create_subscription(String,'/shooting/motion_request',self.request,32)
        self.create_subscription(String,'/motion/nav_candidate',self.nav,8)
        self.create_subscription(String,'/motion/sdk_feedback',self.sdk,16)
        self.create_timer(.01,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    def record(self,kind,**fields):
        row=dict(kind=kind,simNs=self.sim_ns,monoNs=time.monotonic_ns(),context=self.ctx,**fields);self.events.write(json.dumps(row)+'\n');self.events.flush()
    def clock_message(self,msg):
        value=msg.clock.sec*10**9+msg.clock.nanosec;previous=self.authority.active;was_fault=self.authority.clock_fault
        self.authority.observe_clock(value);self.sim_ns=value;self.last_clock_mono=time.monotonic_ns()
        if self.authority.clock_fault and not was_fault and previous:self.revoke(previous,'CLOCK_REWIND')
    def request(self,msg):
        now=time.monotonic_ns()
        try:
            if len(msg.data)>65536:raise ValueError('MESSAGE_BOUND')
            req=json.loads(msg.data);verdict=self.authority.receive(req,self.sim_ns,now)
        except (ValueError,KeyError,TypeError) as exc:self.record('REJECTED',reason=str(exc));return
        self.record(verdict['status'],reason=verdict['reason'],requestId=req.get('id'),requestSeq=req.get('seq'),leaseSHA=digest(req))
        if verdict['status']=='ACCEPTED':
            self.publish_path(req);self.last_path=req['id'];self.last_revoked=None
            self.emit('ACCEPTED',req,'LEASE_VALIDATED_NOT_EXECUTION')
        elif verdict['status']=='REVOKED':self.revoke(req,verdict['reason'])
        elif verdict['status']=='REJECTED':self.emit('REJECTED',req,verdict['reason'])
    def publish_path(self,req):
        path=RosPath();path.header.frame_id='odom';path.header.stamp=stamp(req['issuedSimNs']/1e9)
        for x,y,yaw in req['path']:
            item=PoseStamped();item.header=path.header;item.pose.position.x=x;item.pose.position.y=y;item.pose.orientation.z=math.sin(yaw/2);item.pose.orientation.w=math.cos(yaw/2);path.poses.append(item)
        self.path_pub.publish(path)
    def revoke(self,req,reason):
        self.path_pub.publish(RosPath());self.last_path=None;self.last_revoked=req;self.stop_observer=StopObserver()
        if req:self.emit('REVOKED',req,reason)
        self.record('PATH_REVOKED',requestId=req['id'] if req else None,reason=reason)
    def nav(self,msg):
        try:
            row=json.loads(msg.data)
            if row['context']!=self.ctx or not all(math.isfinite(row[k]) for k in ['v','w']):return
            now=time.monotonic_ns()
            if not 0<=now-row['monoNs']<=150_000_000:return
            self.candidate=row;self.candidate_at=row['monoNs']
        except (ValueError,KeyError,TypeError):return
    def sdk(self,msg):
        try:
            state=json.loads(msg.data)
            if state['context']!=self.ctx:return
            self.state=state
        except (ValueError,KeyError,TypeError):return
    def emit(self,status,req,reason):
        if not req:return
        self.feedback_seq+=1
        row=dict(schema='cameraman.motion-feedback/1',context=self.ctx,feedbackSeq=self.feedback_seq,requestId=req.get('id'),requestSeq=req.get('seq'),
            leaseSHA=digest(req),referenceIdentity=req.get('referenceIdentity'),status=status,reason=reason,simNs=self.sim_ns,monoNs=time.monotonic_ns(),
            sdkState=copy.deepcopy(self.state),qualification='limited-estimated-sdk-feedback',proof=None)
        self.feedback_pub.publish(String(data=json.dumps(row)));self.feedback_log.write(json.dumps(row)+'\n');self.feedback_log.flush()
    def tick(self):
        now=time.monotonic_ns();previous=self.authority.active;req=self.authority.current(self.sim_ns,now)
        if self.last_clock_mono is None or now-self.last_clock_mono>250_000_000:
            req=None;self.authority.active=None;reason='CLOCK_STREAM_STALE'
        else:reason='NO_VALID_LEASE'
        if previous is not None and req is None:self.revoke(previous,'LEASE_EXPIRED_OR_CLOCK_FAULT')
        candidate=self.candidate;allowed=False
        if req and candidate and now-self.candidate_at<=150_000_000:
            allowed=candidate.get('referenceStampNs')==req['issuedSimNs'] and candidate.get('goalActive') is True
            if not allowed:reason='NAVIGATION_REFERENCE_NOT_ACTIVE'
        if allowed and (not self.state or not self.state.get('valid') or not 0<=now-self.state['monoNs']<=250_000_000 or not 0<=self.sim_ns-self.state['simNs']<=100_000_000):
            allowed=False;reason='SDK_FEEDBACK_INVALID_OR_STALE'
        if req and self.has_executed and (not candidate or now-self.candidate_at>150_000_000 or reason=='SDK_FEEDBACK_INVALID_OR_STALE'):
            reason='NAVIGATION_OR_FEEDBACK_FAULT';self.authority.active=None;self.authority.stopped=True;self.revoke(req,reason);req=None;allowed=False
        if allowed:
            v,w=candidate['v'],candidate['w'];reason='BOUND_NAVIGATION_COMMAND'
            if abs(v)>.200001 or abs(w)>.350001:allowed=False;v=w=0.;reason='COMMAND_LIMIT'
        else:v=w=0.
        self.command_seq+=1
        permit=dict(schema='cameraman.motion-permit/1',context=self.ctx,commandSeq=self.command_seq,
            lease=req,leaseSHA=digest(req) if req else None,v=v,w=w,reason=reason,revokeRequest=self.last_revoked if req is None else None)
        self.permit_pub.publish(String(data=json.dumps(permit)))
        state=self.state;status=None;associated=None
        if req and state and state.get('valid') and state.get('gateReason')=='PERMIT_VALID' and state.get('permitSourceReason')=='BOUND_NAVIGATION_COMMAND' and 0<=now-state['monoNs']<=250_000_000 and state.get('requestId')==req['id'] and state.get('leaseSHA')==digest(req):
            status='EXECUTING';associated=req
            if abs(state['commandV'])>0 or abs(state['commandW'])>0:self.has_executed=True
        elif self.last_revoked:
            associated=self.last_revoked
            if not state or state.get('requestId')!=associated['id'] or state.get('leaseSHA')!=digest(associated):status='UNKNOWN'
            elif self.stop_observer.update(state,self.sim_ns,now):status='STOPPED'
            elif not state or not state.get('valid') or now-state.get('monoNs',0)>250_000_000:status='UNKNOWN'
            else:status='STOPPING'
        elif req and not allowed:status='WAITING_EXECUTION';associated=req
        if status:
            signature=(associated['id'],status)
            if signature!=self.last_feedback_signature or now-self.last_feedback_at>=100_000_000:
                self.emit(status,associated,'SDK_APPLIED_BOUND_REQUEST' if status=='EXECUTING' else 'ESTIMATED_STOP_STATE')
                self.last_feedback_signature=signature;self.last_feedback_at=now
    def close(self):
        self.authority.active=None;self.tick();self.path_pub.publish(RosPath());self.events.close();self.feedback_log.close();self.destroy_node()

def main():
    p=argparse.ArgumentParser();p.add_argument('--context',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=LeaseGuard(json.loads(a.context.read_text()),a.out);end=False
    (a.out/'READY.json').write_text(json.dumps(dict(context=node.ctx)))
    def stop(*_):nonlocal end;end=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:
        while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.01)
    finally:node.close();rclpy.shutdown()
if __name__=='__main__':main()
