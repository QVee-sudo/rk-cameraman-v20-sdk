"""Two unchanged goal algorithms behind one ROS observation/reference boundary."""
import argparse,concurrent.futures,hashlib,json,math,os,select,signal,socket,subprocess,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock as RosClock
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from rk_cameraman_follow_interfaces.msg import CaptureSample,StateSample,MotionReference,ExecutionFeedback
from configuration import configure_node
from policy import ns,digest
from wire import context_dict,reference_msg,reference_dict,nanos,stamp
from world import write_png
from subject_ranging import subject_range
from reference_gate import effective_reference
from native_path import native_forecast_path
from clock_policy import uses_ros_time,age_valid,business_timer,observation_fresh
from processing_inputs import native_step_ready,result_ready,processed_input_ros
from model_transport import request_model
from inference_startup import model_rpc,require_backend,require_ready
from vision_health import VisionHealth
from rk_cameraman_visual_follow.follow_intent import FollowIntentController,FollowIntentSettings,FollowMode,bearing_from_box
from rk_cameraman_visual_follow.reference_path import build_reference_path,ReferencePathSettings
from rk_cameraman_visual_follow.servo import GimbalServo
ROOT=Path(__file__).resolve().parents[4]
def state_dto(m):
 od=m.odometry;pos=od.pose.pose.position;q=od.pose.pose.orientation;v=od.twist.twist.linear;w=od.twist.twist.angular;yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z);c=m.core_camera_position
 camera=dict(x=c.x,y=c.y,z=c.z,yaw=m.core_camera_yaw,pitch=m.core_camera_pitch);world_vx=v.x*math.cos(yaw)-v.y*math.sin(yaw);world_vy=v.x*math.sin(yaw)+v.y*math.cos(yaw)
 return dict(time=nanos(m.header.stamp)/1e9,self=dict(camera=camera,speed=abs(v.x),velocity=dict(x=-world_vy,y=0.,z=world_vx)),odometry=dict(x=pos.x,y=pos.y,yaw=yaw,speed=v.x),odometryValid=m.valid,guards=list(m.guards),imu=dict(acceleration=[getattr(m.imu.linear_acceleration,a) for a in ['x','y','z']],gyro=[getattr(m.imu.angular_velocity,a) for a in ['x','y','z']]),joints=dict(zip(m.joints.name,m.joints.position)))
class Planner:
 def __init__(self,out,ctx,cfg):
  self.init_timeout=cfg.get('planner_init_timeout_s',5.)
  self.log=(out/'planner.stderr').open('xb');self.process=subprocess.Popen([os.environ.get('CAMERAMAN_NODE','/opt/node-v22.16.0-linux-x64/bin/node'),str(Path(__file__).with_name('planner.mjs'))],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,env=dict(os.environ,CAMERAMAN_SIM_MAX_SPEED=str(cfg['max_speed_m_s']),CAMERAMAN_RANGING_BACKEND=cfg.get('ranging_backend','native_depth')))
  self.request(dict(op='init',context=dict(sessionId=ctx['session'],epoch=ctx['epoch']),delays=dict(odometry=0,imu=0,vision=0)))
 def request(self,row):
  self.process.stdin.write((json.dumps(row,allow_nan=False)+'\n').encode());self.process.stdin.flush()
  if not select.select([self.process.stdout],[],[],self.init_timeout if row['op']=='init' else .5)[0]:raise TimeoutError('CORE_RESPONSE_BUDGET')
  raw=self.process.stdout.readline(1024*1024);reply=json.loads(raw)
  if not reply.get('ok'):raise ValueError(reply)
  return reply
 def close(self):
  try:self.request(dict(op='close'));self.process.stdin.close();self.process.wait(timeout=5)
  finally:
   if self.process.poll() is None:self.process.kill();self.process.wait(timeout=3)
   self.log.close()
class FollowApplication(Node):
 def __init__(self,args):
  super().__init__('follow_application');self.cfg,cid=configure_node(self,args.config,args.scheme);self.ctx=json.loads(args.context.read_text());assert cid==self.ctx['config'];self.out=args.out;self.scheme=args.scheme;self.sim=0;self.seq=0;self.last=None;self.last_signature=None;self.cache={};self.state=None;self.messages=[];self.feedback=None;self.frame=None;self.pending=None;self.future=None;self.last_capture_sim=-1;self.model_index=0;self.last_core_sim=-1;self.stopped=False;self.dropped=0;self.native_last=None
  self.ranging_backend=self.cfg.get('ranging_backend','native_depth')
  self.startup_readiness=require_ready(model_rpc(os.environ['CAMERAMAN_MODEL_SOCKET'],dict(op='status'),timeout=5),budget_ms=self.cfg['observation_wall_ms'],ranging_backend=self.ranging_backend,operation='status')
  self.vision_health=VisionHealth(self.cfg['observation_sim_ms'],self.cfg['observation_wall_ms'],ros_time=uses_ros_time(self.cfg))
  self.input_receipts=(self.out/'APP-INPUT-RECEIPTS.jsonl').open('x');self.range_log=(self.out/'RANGING.jsonl').open('x')
  (self.out/'public/rgb').mkdir(parents=True,exist_ok=True);self.log=(self.out/'REFERENCES.jsonl').open('x');self.vision_log=(self.out/'VISION.jsonl').open('x');self.core_log=(self.out/'CORE.jsonl').open('x');self.pool=concurrent.futures.ThreadPoolExecutor(max_workers=1)
  self.model_done=self.create_guard_condition(self.tick) if uses_ros_time(self.cfg) else None
  self.planner=Planner(self.out,self.ctx,self.cfg) if self.scheme=='native_depth' else None
  self.controller=FollowIntentController(FollowIntentSettings(max_speed_m_s=self.cfg['max_speed_m_s'],target_height_fraction=self.cfg['target_height_fraction'],scale_metric=self.cfg['scale_metric']))
  self.path_settings=ReferencePathSettings();self.servo=GimbalServo(center=(.5,.42),loss_strategy=self.cfg['loss_strategy'])
  self.refs=self.create_publisher(MotionReference,'/follow/reference',8);self.status=self.create_publisher(DiagnosticArray,'/follow/status',8)
  self.create_subscription(RosClock,'/clock',self.clock_message,10);self.create_subscription(StateSample,'/follow/state',self.state_message,32);self.create_subscription(CaptureSample,'/follow/capture',self.capture,2);self.create_subscription(ExecutionFeedback,'/follow/execution_feedback',self.feedback_message,16);self.create_subscription(ExecutionFeedback,'/follow/sdk_feedback',self.feedback_message,16)
  business_timer(self,1/self.cfg['native_core_hz'],self.tick,self.cfg);(self.out/'APPLICATION-CONFIG.json').write_text(json.dumps(dict(id=cid,values=self.cfg,context=self.ctx,perception='Frozen P26 YOLO/STARK public input for BOTH goal backends; teammate SparseTrack runtime NOT_EXECUTED')));(self.out/'APPLICATION-READY.json').write_text(json.dumps(dict(context=self.ctx,pid=os.getpid())))
 def trace_input(self,kind,value,sequence=None):
  self.input_receipts.write(json.dumps(dict(kind=kind,receivedROS=value,sequence=sequence,callbackSteadyNs=time.monotonic_ns(),cachedClockROS=self.sim,cachedStateROS=nanos(self.state.header.stamp) if self.state else -1,processedROS=self.last_core_sim))+'\n')
 def clock_message(self,msg):
  value=nanos(msg.clock);self.trace_input('clock',value)
  if value<self.sim:self.stop('CLOCK_REWIND_NEW_CONTEXT_REQUIRED')
  self.sim=value
  if self.cfg.get('lockstep_execution',False) and self.state and nanos(self.state.header.stamp)==self.sim:self.tick()
 def state_message(self,m):
  self.trace_input('state',nanos(m.header.stamp),m.sequence)
  if context_dict(m.context)!=self.ctx:return
  if self.state and m.sequence<=self.state.sequence:return
  self.state=m
  if self.scheme=='native_depth':
   dto=state_dto(m);sampled=nanos(m.header.stamp)//1_000_000;self.messages.extend([dict(channelId='odometry',seq=m.sequence,sampledAtMs=sampled,payload=dto),dict(channelId='imu',seq=m.sequence,sampledAtMs=sampled,payload=dto['imu'])]);self.messages=self.messages[-128:]
  if self.cfg.get('lockstep_execution',False) and nanos(m.header.stamp)==self.sim:self.tick()
 def feedback_message(self,m):
  if context_dict(m.context)==self.ctx and (self.feedback is None or (nanos(m.header.stamp)>=nanos(self.feedback.header.stamp) if uses_ros_time(self.cfg) else m.steady_ns>=self.feedback.steady_ns)):self.feedback=m
 def capture(self,m):
  if context_dict(m.context)!=self.ctx or self.stopped:return
  if self.cfg['test_cut_sim_s']>=0 and nanos(m.header.stamp)>=self.cfg['test_cut_sim_s']*1e9:return
  if nanos(m.header.stamp)!=nanos(m.rgb.header.stamp) or nanos(m.header.stamp)!=nanos(m.depth.header.stamp) or nanos(m.header.stamp)!=nanos(m.state.header.stamp):return
  hz=self.cfg['rgb_2d_hz'] if self.scheme=='rgb_2d' else self.cfg['native_vision_hz']
  if nanos(m.header.stamp)<self.last_capture_sim+round(1e9/hz)-1:return
  self.last_capture_sim=nanos(m.header.stamp)
  if self.future is None:self.start(m)
  else:
   if self.pending is not None:self.dropped+=1
   self.pending=m
 def start(self,m):
  index=self.model_index;self.model_index+=1
  if self.model_index>self.cfg.get('max_model_samples',130):self.stop('MODEL_SAMPLE_BOUND');return
  self.future=self.pool.submit(self.process_capture,m,index,time.monotonic_ns())
  if self.model_done:self.future.add_done_callback(lambda _:self.model_done.trigger())
 def process_capture(self,m,index,submitted_wall):
  worker_started=time.monotonic_ns()
  rgb=np.frombuffer(bytes(m.rgb.data),dtype=np.uint8).reshape(m.rgb.height,m.rgb.step)[:,:m.rgb.width*3].reshape(m.rgb.height,m.rgb.width,3).copy();path=self.out/'public/rgb'/f'{index:04d}.png';write_png(path,rgb);sha=hashlib.sha256(path.read_bytes()).hexdigest();t=nanos(m.header.stamp)/1e9
  frame=dict(schema='v1-public-frame/0.1',runId=self.ctx['session'],streamId=self.ctx['session']+'/rgb',frameIndex=index,imagePath=self.ctx['session']+'/public/rgb/'+path.name,imageSha256=sha,width=m.rgb.width,height=m.rgb.height,capturedAtSimSeconds=t)
  request=dict(op='frame',shotEpoch=1,requestId=f"{self.ctx['session']}-{index}",selectionId=self.ctx['session']+'/person',modelRunId=self.ctx['session']+'/model',frame=frame)
  request_started=time.monotonic_ns()
  reply=request_model(os.environ['CAMERAMAN_MODEL_SOCKET'],request,self.cfg.get('model_request_timeout_s',20.))
  reply_received=time.monotonic_ns()
  require_backend(reply,self.ranging_backend,operation='frame')
  result=reply['result'];bbox=result.get('bboxPixels');dto=state_dto(m.state);measurement=None
  if self.scheme=='native_depth':
   backend=self.ranging_backend;depth=None
   if backend=='native_depth':depth=np.frombuffer(bytes(m.depth.data),dtype='<f4').reshape(m.depth.height,m.depth.step//4)[:,:m.depth.width]
   measurement,range_report=subject_range(backend,bbox,np.asarray(m.camera_info.k).reshape(3,3),dto['self']['camera'],t,native_depth=depth,learned=reply.get('learnedDepth'),height_prior_m=self.cfg.get('subject_height_prior_m',1.7),image_shape=(m.rgb.height,m.rgb.width),image_sha=sha)
   self.range_log.write(json.dumps(dict(captureId=m.capture_id,imageSHA256=sha,bboxPixels=bbox,cameraK=list(m.camera_info.k),imageShape=[m.rgb.height,m.rgb.width],measurement=measurement,**range_report),allow_nan=False)+'\n');self.range_log.flush()
  public_frame={k:v for k,v in frame.items() if k!='imagePath'};public_frame.update(schema='v1-rgb-frame/0.1',colorSpace='sRGB',channelOrder='RGB',captureMode='offline-render-capture',sourceFPS=dict(numerator=15,denominator=1));selection=reply['selection'];selection['initializationSource']='manual'
  timing=dict(queueWaitMs=(worker_started-submitted_wall)/1e6,prepareRequestMs=(request_started-worker_started)/1e6,modelRoundTripMs=(reply_received-request_started)/1e6,postprocessMs=(time.monotonic_ns()-reply_received)/1e6)
  return dict(timing=timing,capture=m,index=index,source_sim=nanos(m.header.stamp),source_wall=m.captured_steady_ns,bbox=bbox,result=result,payload=dict(frame=public_frame,result=result,selection=selection,measurement=measurement,cameraPose=dto['self']['camera']),imageSHA=sha,image=str(path.relative_to(self.out)))
 def new_reference(self,points,source_sim,source_wall,gimbal,reason,speed=None,native=None,action=0):
  self.seq+=1;now=time.monotonic_ns();issued=self.sim;expires_sim=min(source_sim+ns(self.cfg['observation_sim_ms']),issued+ns(self.cfg['reference_sim_ms']));expires_wall=min(source_wall+ns(self.cfg['observation_wall_ms']),now+ns(self.cfg['reference_wall_ms']))
  if native:
   issued=round(native['issuedAt']*1e9);expires_sim=min(expires_sim,round(native['validUntil']*1e9));expires_wall=min(expires_wall,now+max(0,expires_sim-self.sim)) if not uses_ros_time(self.cfg) else 0
  if uses_ros_time(self.cfg):expires_wall=0
  r=dict(context=self.ctx,id=f"{self.ctx['boot']}/{self.seq}",sequence=self.seq,action=action,issued_sim=issued,source_sim=source_sim,expires_sim=expires_sim,issued_wall=now,source_wall=source_wall,expires_wall=expires_wall,core=[native['sessionId'],native['sequence'],float(native['issuedAt'])] if native else [self.ctx['session'],self.seq,float(issued/1e9)],path=[[float(v) for v in p] for p in points],speed_limit=float(self.cfg['max_speed_m_s'] if speed is None else speed),has_gimbal=gimbal is not None,gimbal=[float(v) for v in gimbal] if gimbal else [0.,0.],reason=reason)
  return r
 def publish(self,r):
  # Canonical wire representation is hashed and logged before any transmission.
  r=reference_dict(reference_msg(r));self.refs.publish(reference_msg(r));self.log.write(json.dumps(dict(sim=self.sim,wall=time.monotonic_ns(),reference=r,hash=digest(r)))+'\n');self.log.flush();self.last=r
 def stop(self,reason,terminal=True):
  if terminal and self.stopped:return
  r=self.new_reference([],self.sim,time.monotonic_ns(),None,reason,action=2 if terminal else 1);self.publish(r)
  if terminal:self.stopped=True
 def rgb_update(self,row):
  m=row['capture'];dto=state_dto(m.state);bbox=row['bbox'];q=m.state.odometry.pose.pose.orientation;yaw=dto['odometry']['yaw'];pose=(dto['odometry']['x'],dto['odometry']['y'],yaw);T=np.asarray(m.state.odom_from_optical).reshape(4,4);cy,sy=math.cos(yaw),math.sin(yaw);base_from_optical=np.array([[cy,sy,0],[-sy,cy,0],[0,0,1]])@T[:3,:3];K=(m.camera_info.k[0],m.camera_info.k[4],m.camera_info.k[2],m.camera_info.k[5]);xyxy=(bbox[0],bbox[1],bbox[0]+bbox[2],bbox[1]+bbox[3]) if bbox else None;bearing=bearing_from_box(xyxy,K,base_from_optical) if bbox else None
  joints=dto['joints'];angles=(joints['gimbal_yaw_joint'],joints['gimbal_pitch_joint']);t=row['source_sim']/1e9;center=(bbox[0]+bbox[2]/2,bbox[1]+bbox[3]/2) if bbox else None
  servo=self.servo.update(t,center,(m.rgb.width,m.rgb.height),angles,target_bearing_rad=bearing,search_allowed=abs(dto['odometry']['speed'])<=.08)
  intent=self.controller.update(t,xyxy,(m.rgb.width,m.rgb.height),bearing,gimbal_yaw_rad=angles[0]);points=build_reference_path(pose,intent,self.path_settings);speed=math.floor(intent.speed_m_s*100+1e-9)/100 if points else 0.
  if points and intent.mode==FollowMode.TURN_ONLY:speed=self.cfg['max_speed_m_s']
  if points and speed>0:self.publish(self.new_reference(points,row['source_sim'],row['source_wall'],servo.target_rad,intent.reason,speed=speed))
  elif self.last and self.last['action']==0:self.stop(intent.reason,terminal=False)
  self.view=dict(state=intent.mode.value,reason=intent.reason,scheme=self.scheme)
 def native_tick(self):
  if self.sim==self.last_core_sim:return
  if self.cfg.get('lockstep_execution',False) and not native_step_ready(self.sim,nanos(self.state.header.stamp) if self.state else None,self.cfg['native_core_hz']):return
  self.last_core_sim=self.sim;now_ms=self.sim//1_000_000;messages=[m for m in self.messages if m['sampledAtMs']<=now_ms];self.messages=[m for m in self.messages if m['sampledAtMs']>now_ms];feedback=None;f=self.feedback
  if f and (age_valid(self.sim,nanos(f.header.stamp),ns(self.cfg['feedback_timeout_ms'])) if uses_ros_time(self.cfg) else 0<=time.monotonic_ns()-f.steady_ns<=ns(self.cfg['feedback_timeout_ms'])) and f.core_session_id:
   feedback=dict(sessionId=f.core_session_id,sequence=f.core_sequence,issuedAt=f.core_issued_at if f.status=='EXECUTING' else None,timestamp=nanos(f.header.stamp)/1e9,status='limited' if f.status in ['EXECUTING','STOPPING','STOPPED'] else 'unknown',phase='following' if f.status=='EXECUTING' else 'stopped' if f.status=='STOPPED' else 'braking',proof=None)
  reply=self.planner.request(dict(op='tick',time=self.sim/1e9,messages=messages,stop=self.stopped,executionFeedback=feedback));self.view=dict(state=reply['state'],reason=reply['reason'],scheme=self.scheme);ref=effective_reference(reply,self.native_last,self.sim/1e9);self.native_last=ref;self.core_log.write(json.dumps(reply)+'\n')
  signature=(ref['sessionId'],ref['sequence']) if ref else None
  if signature==self.last_signature:return
  self.last_signature=signature
  if ref and self.state and self.frame:
   dto=state_dto(self.state);od=dto['odometry'];cam=dto['self']['camera']
   try:points=native_forecast_path(ref,od,cam)
   except (ValueError,KeyError,TypeError):self.stop('PATH_BOUND');return
   orient=ref['control']['orientation'];j=dto['joints'];gyaw=j['gimbal_yaw_joint']-math.remainder(orient['yaw']-cam['yaw'],math.tau);gpitch=j['gimbal_pitch_joint']+orient['pitch']-cam['pitch'];gimbal=(max(-.35,min(.35,gyaw)),max(-.12,min(.12,gpitch)))
   source_sim=round(ref['sourceTime']*1e9);source_wall=self.cache.get(source_sim)
   if source_wall is None:return
   self.publish(self.new_reference(points,source_sim,source_wall,gimbal,reply['reason'],native=ref))
  elif self.last and self.last['action']==0:self.stop(reply['reason'],terminal=reply['state']=='HOLD')
 def tick(self):
  if self.sim>=self.cfg['stop_sim_s']*1e9 and not self.stopped:self.stop('OPERATOR_STOP')
  if result_ready(self.cfg,self.future,self.sim):
   try:
    row=self.future.result();now=time.monotonic_ns();health=self.vision_health.observe(row['source_sim'],self.sim,row['source_wall'],now);fresh=observation_fresh(self.cfg,row['source_sim'],self.sim,row['source_wall'],now);self.vision_log.write(json.dumps(dict(index=row['index'],capture_id=row['capture'].capture_id,source_sim=row['source_sim'],source_wall=row['source_wall'],received_wall=now,fresh=fresh,bbox=row['bbox'],image=row['image'],imageSHA=row['imageSHA'],health=health,timing=row['timing'],runtimeBudgetExceeded=not age_valid(now,row['source_wall'],ns(self.cfg['observation_wall_ms']))))+'\n');self.vision_log.flush()
    self.completed_capture_id=row['capture'].capture_id
    if fresh and not self.stopped:
     self.frame=row;self.cache[row['source_sim']]=row['source_wall']
     while len(self.cache)>128:self.cache.pop(min(self.cache))
     if self.scheme=='rgb_2d':self.rgb_update(row)
     else:self.messages.append(dict(channelId='vision',seq=row['index']+1,sampledAtMs=row['source_sim']//1_000_000,payload=row['payload']))
   except Exception as exc:self.stop('MODEL_OR_ADAPTER_ERROR:'+str(exc))
   self.future=None
   if self.pending is not None and not self.stopped:m=self.pending;self.pending=None;self.start(m)
  if self.scheme=='native_depth':self.native_tick()
  view=getattr(self,'view',dict(state='WAIT_INPUT',reason='awaiting-source',scheme=self.scheme));view=dict(view,reference_id=self.last['id'] if self.last else '',reference_action=self.last['action'] if self.last else -1,input_processed_ros=processed_input_ros(self.scheme,self.sim,nanos(self.state.header.stamp) if self.state else -1,self.last_core_sim),state_ros=nanos(self.state.header.stamp) if self.state else -1,state_sequence=self.state.sequence if self.state else -1,completed_capture_id=getattr(self,'completed_capture_id',0),terminal_stopped=self.stopped);self.status.publish(DiagnosticArray(header=type(self.state.header)(stamp=stamp(self.sim)) if self.state else __import__('std_msgs.msg',fromlist=['Header']).Header(stamp=stamp(self.sim)),status=[DiagnosticStatus(name='follow/application',message=view['state'],values=[KeyValue(key=k,value=str(v)) for k,v in view.items()])]))
 def close(self):
  self.stop('APPLICATION_CLOSE');self.pool.shutdown(wait=True,cancel_futures=True)
  if self.planner:self.planner.close()
  (self.out/'VISION-HEALTH.json').write_text(json.dumps(self.vision_health.summary(),indent=2))
  self.log.close();self.vision_log.close();self.core_log.close();self.input_receipts.close();self.range_log.close();self.destroy_node()
def main():
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--context',type=Path,required=True);p.add_argument('--scheme',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args(remove_ros_args()[1:]);rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=FollowApplication(a);end=False
 def stop(*_):nonlocal end;end=True
 signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
 try:
  while rclpy.ok() and not end:rclpy.spin_once(node,timeout_sec=.01)
 finally:node.close();rclpy.shutdown()
if __name__=='__main__':main()
