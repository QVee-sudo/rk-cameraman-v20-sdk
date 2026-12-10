"""Wait for public input/guard processing, never for future controller progress."""
import json,time
class ExecutionBarrier:
 def __init__(self,node,out):
  from diagnostic_msgs.msg import DiagnosticArray
  self.guard_samples={};self.binding_samples={};self.application={};self.guard={};self.sensor={};self.binding={};self.nav_ns=-1;self.nav_reason='';self.log=(out/'EXECUTION-BARRIER.jsonl').open('x')
  def application(m):self.application={v.key:v.value for s in m.status for v in s.values}
  node.create_subscription(DiagnosticArray,'/follow/status',application,16)
  def guard(m):
   self.guard={v.key:v.value for s in m.status for v in s.values};self.guard_samples[int(self.guard.get('permit_sequence',-1))]=self.guard.copy()
   while len(self.guard_samples)>128:self.guard_samples.pop(min(self.guard_samples))
  def nav(m):self.nav_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec;self.nav_reason=m.status[0].message if m.status else '';self.sensor={v.key:v.value for s in m.status for v in s.values}
  def binding(m):
   self.binding={v.key:v.value for s in m.status for v in s.values}
   if self.binding.get('emitted')=='True':self.binding_samples[int(self.binding['candidate_sequence'])]=self.binding.copy()
   while len(self.binding_samples)>128:self.binding_samples.pop(min(self.binding_samples))
  node.create_subscription(DiagnosticArray,'/follow/guard_diagnostic',guard,16);node.create_subscription(DiagnosticArray,'/avoidance/status',nav,16);node.create_subscription(DiagnosticArray,'/follow/navigation_binding',binding,16)
 def settle(self,bridge,executor,seconds=12):
  tick=round(bridge.sim.time_s*1e9);started=time.monotonic();last_resend=started;resends=0
  while time.monotonic()-started<seconds:
   executor.spin_once(timeout_sec=.002);p=getattr(bridge,'last_permission_received',{});g=getattr(self,'guard_samples',{}).get(p.get('sequence'),self.guard)
   binding=getattr(self,'binding_samples',{}).get(int(g.get('candidate_sequence',-1)),self.binding)
   processed=int(g.get('decision_ros',-1))>=tick and self.nav_ns>=tick and p.get('issued_sim',-1)>=tick and p.get('accepted',False)
   sensor_tick=getattr(bridge,'navigation_depth_published_ns',-1)
   sensor_ready=sensor_tick<0 or (int(self.sensor.get('depth_stamp_ns',-1))>=sensor_tick and int(self.sensor.get('obstacles_stamp_ns',-1))>=sensor_tick and self.sensor.get('sensor_tf_ready')=='True')
   application_ready=int(self.application.get('input_processed_ros',-1))>=tick and int(self.application.get('state_ros',-1))>=tick
   terminal_confirmed=self.application.get('terminal_stopped')=='True' and self.application.get('reference_action')=='2' and self.application.get('reference_id','')==g.get('received_reference_id','') and p.get('id')==self.application.get('reference_id') and p.get('v')==0 and p.get('w')==0
   application_ready=application_ready or terminal_confirmed
   reference_received=self.application.get('reference_id','')==g.get('received_reference_id','')==self.guard.get('received_reference_id','')
   pending=g.get('pending_id','');active=g.get('active_id','')
   # Controller Server runs a wall-paced compute loop. At its 20 Hz ROS boundary
   # wait for its actual feedback -> raw -> filtered chain; zero is a valid result.
   due=tick-getattr(self,'last_control_ros',-1)>=50_000_000
   needs_command=bool(pending) and (pending!=active or due) and self.nav_reason in ('PLAN_ACCEPTED','PLANNER_ZERO','COMMAND_MISMATCH','COMMAND_STALE','REFERENCE_LIMIT_PENDING','NO_ACTIVE_PLAN')
   command_ready=binding.get('decision')=='QUALIFIED' and binding.get('request_id')==pending and int(binding.get('candidate_ros',-1))>=tick
   zero=p.get('v')==0 and p.get('w')==0
   bound=bool(g.get('matched')=='True' and p.get('id')==g.get('active_id') and p.get('sequence')==int(g.get('permit_sequence',-1)))
   command_committed=command_ready and bound and g.get('active_id')==pending and int(g.get('candidate_sequence',-1))>=int(binding.get('candidate_sequence',0))
   if command_committed and processed:self.last_control_ros=tick
   withdrawn=self.binding.get('decision')=='WITHDRAW' and int(self.binding.get('candidate_sequence',-1))>int(g.get('candidate_sequence',-1))
   if processed and (not withdrawn or zero) and application_ready and reference_received and sensor_ready and (zero or bound) and (not needs_command or command_committed):
    self.log.write(json.dumps(dict(rosTimeS=bridge.sim.time_s,waitMs=(time.monotonic()-started)*1000,retransmits=resends,guard=g,application=self.application,referenceReceived=reference_received,needsCommand=needs_command,commandReady=command_ready,commandCommitted=command_committed,sensor=self.sensor,binding=binding,navReason=self.nav_reason,permit=p,zeroCommandAccepted=zero,newPhysics=0))+'\n');self.log.flush();return
   if time.monotonic()-last_resend>=.15:
    from rosgraph_msgs.msg import Clock
    from wire import stamp
    bridge.clock_pub.publish(Clock(clock=stamp(tick)))
    if bridge.last_state is not None:bridge.state_pub.publish(bridge.last_state)
    if hasattr(bridge,'last_base_tf'):bridge.tf.sendTransform(bridge.last_base_tf)
    if hasattr(bridge,'last_depth_messages'):bridge.return_pub.publish(bridge.last_depth_messages[0]);bridge.obstacle_pub.publish(bridge.last_depth_messages[1])
    resends+=1;last_resend=time.monotonic()
  self.log.write(json.dumps(dict(failed=True,rosTimeS=bridge.sim.time_s,guard=self.guard,application=self.application,sensor=self.sensor,binding=self.binding,permit=getattr(bridge,'last_permission_received',{}),retransmits=resends))+'\n');self.log.flush();raise TimeoutError('ROS_INPUT_GUARD_PROCESSING_ACK')
 def close(self):self.log.close()
