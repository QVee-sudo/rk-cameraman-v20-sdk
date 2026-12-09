"""Final permit check at the only SDK MotionCommand application point."""
import json,sys,time
from pathlib import Path
from dataclasses import replace
from std_msgs.msg import String
from rk_cameraman_sim import MotionCommand
from rk_cameraman_nav2.mujoco_bridge import MuJoCoBridge
ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'src/interfaces/motion-lease'))
from contract import CommandGate,StopObserver,digest
class LeasedMuJoCoBridge(MuJoCoBridge):
    def __init__(self,sim,ctx,out,gimbal_rgb=False):
        self.ctx=ctx;self.gate=CommandGate(ctx);self.feedback_seq=0;self.ignored_legacy_twists=0
        super().__init__(sim,gimbal_rgb=gimbal_rgb)
        self.feedback_pub=self.create_publisher(String,'/motion/sdk_feedback',16)
        self.create_subscription(String,'/motion/authorized_command',self.permit,16)
        self.audit=(out/'SDK-GATE.jsonl').open('x');self.last_snapshot=None;self.feedback_mode='normal';self.stop_observer=StopObserver();self.stop_request_id=None
    def receive_velocity(self,msg):self.ignored_legacy_twists+=1
    def permit(self,msg):
        try:self.gate.receive(json.loads(msg.data),round(self.sim.time_s*1e9),time.monotonic_ns())
        except (ValueError,TypeError,KeyError):self.gate.rejected+=1
    def reset_context(self,ctx):self.ctx=ctx;self.gate.reset(ctx);self.stop_observer=StopObserver();self.stop_request_id=None
    def step(self):
        before=self.sim.observation;valid=bool(before.odometry_valid and not before.guards)
        decision_sim=round(self.sim.time_s*1e9);decision_mono=time.monotonic_ns()
        v,w=self.gate.output(decision_sim,decision_mono,valid)
        self.command=replace(self.command,speed_m_s=v,yaw_rate_rad_s=w);self.last_command=time.monotonic()
        if self.gate.authority.current(decision_sim,decision_mono) is None:
            joints={x.name:x.position_rad for x in before.joints}
            self.command=replace(self.command,gimbal_yaw_rad=joints['gimbal_yaw_joint'],gimbal_pitch_rad=joints['gimbal_pitch_joint'])
        observation=super().step();self.feedback_seq+=1;od=observation.odometry;req=self.gate.last_request
        state=dict(schema='cameraman.sdk-motion-feedback/1',context=self.ctx,seq=self.feedback_seq,simNs=round(observation.time_s*1e9),monoNs=time.monotonic_ns(),
            valid=bool(observation.odometry_valid and not observation.guards),v=od.forward_speed_m_s,lateralV=od.left_speed_m_s,yawRate=od.yaw_rate_rad_s,
            commandV=observation.command.speed_m_s,commandW=observation.command.yaw_rate_rad_s,commandSeq=self.gate.command_seq,
            requestId=req['id'] if req else None,leaseSHA=digest(req) if req else None,gateReason=self.gate.reason,
            expiresSimNs=req['expiresSimNs'] if req else None,expiresMonoNs=req['expiresMonoNs'] if req else None,
            decisionSimNs=decision_sim,decisionMonoNs=decision_mono,referenceIdentity=req['referenceIdentity'] if req else None,
            permitSourceReason=self.gate.command['reason'] if self.gate.command else None,
            feedbackMeaning='SDK.step applied command plus estimated state, not torque or physical safety proof')
        if self.feedback_mode=='invalid':state.update(valid=False,injectedFeedbackInvalid=True)
        if state['requestId']!=self.stop_request_id:self.stop_request_id=state['requestId'];self.stop_observer=StopObserver()
        if self.gate.reason=='PERMIT_VALID':state['executionState']='EXECUTING' if state['permitSourceReason']=='BOUND_NAVIGATION_COMMAND' else 'WAITING_EXECUTION'
        elif not state['valid']:state['executionState']='UNKNOWN'
        elif req:state['executionState']='STOPPED' if self.stop_observer.update(state,state['simNs'],state['monoNs']) else 'STOPPING'
        else:state['executionState']='IDLE'
        if self.feedback_mode!='drop':self.feedback_pub.publish(String(data=json.dumps(state)))
        self.audit.write(json.dumps(state)+'\n');self.last_snapshot=state
        return observation
    def close_gate(self):self.audit.close()
