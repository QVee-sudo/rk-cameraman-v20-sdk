"""Finite actual MuJoCo -> typed ROS -> shared Nav2 -> permit -> SDK demonstration."""
import argparse,hashlib,json,os,signal,subprocess,sys,time,uuid
from pathlib import Path
import numpy as np
import yaml,mujoco,rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from diagnostic_msgs.msg import DiagnosticArray
from rk_cameraman_nav2.velocity_safety import CONTROLLER_SPEED_TOPIC
from rk_cameraman_follow_interfaces.msg import ExecutionFeedback
ROOT=Path(__file__).resolve().parents[4]
sys.path.append(str(ROOT/'src/adapters/mujoco/camp'))
from configuration import load_profile,config_id
from execution_barrier import ExecutionBarrier
from navigation_startup import wait_navigation_ready
from navigation_profile import parameters_for_profile
from inference_startup import prepare_inference

def main():
 p=argparse.ArgumentParser();p.add_argument('--sdk',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--scheme',choices=['rgb_2d','native_depth'],required=True);p.add_argument('--scenario',choices=['normal','app-crash','guard-crash'],default='normal');p.add_argument('--config',type=Path);p.add_argument('--navigation-camera',type=Path);a=p.parse_args();a.out.mkdir(parents=True)
 profile=(a.config or ROOT/'config/follow_runtime/ros_time.yaml').resolve();cfg=load_profile(profile,a.scheme);ctx=dict(session=a.out.name,boot=uuid.uuid4().hex,epoch=1,config=config_id(cfg));context=a.out/'context.json';context.write_text(json.dumps(ctx))
 if a.navigation_camera or cfg.get('navigation_camera'):
  calibration=(a.navigation_camera or ROOT/cfg['navigation_camera']).resolve()
  if not calibration.is_file():raise FileNotFoundError(calibration)
  os.environ['CAMERAMAN_NAV_CALIBRATION']=str(calibration)
  (a.out/'NAVIGATION-CAMERA-CONFIG.json').write_text(json.dumps(dict(path=str(calibration),sha256=hashlib.sha256(calibration.read_bytes()).hexdigest(),values=json.loads(calibration.read_text()))))
 from rk_cameraman_sim.worlds import geom_options
 from rk_cameraman_nav2.mujoco_bridge import make_world
 from world import make_camp_world,camp_simulation,write_png
 from bridge import UnifiedBridge
 world=make_world(str(make_camp_world(a.sdk,ROOT/'maps/mujoco/camp-v2',a.out/'camp.xml')),'flat',a.out)
 params,nav_proof=parameters_for_profile(yaml.safe_load((a.sdk/'ros2/rk_cameraman_nav2/config/nav2_params.yaml').read_text()),cfg);nav=a.out/'nav2.yaml';nav.write_text(yaml.safe_dump(params,sort_keys=False));(a.out/'NAVIGATION-PROFILE.json').write_text(json.dumps(nav_proof,indent=2))
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);observer=Node('follow_observer');executor=SingleThreadedExecutor();executor.add_node(observer);status={};feedback=[];execution_barrier=ExecutionBarrier(observer,a.out) if cfg.get('lockstep_execution',False) else None
 observer.create_subscription(DiagnosticArray,'/follow/status',lambda m:status.update({v.key:v.value for s in m.status for v in s.values}),16)
 observer.create_subscription(ExecutionFeedback,'/follow/execution_feedback',lambda m:feedback.append(dict(sim=m.header.stamp.sec+m.header.stamp.nanosec/1e9,issuer=m.issuer,status=m.status,request=m.request_id,reason=m.reason)),32)
 children=[];logs=[];exits=[];rows=[];injections=[];error=None;bridge=overview=None;started=time.monotonic();counters=dict(physicsSteps=0,controlTicks=0,nativeRGB=0,nativeDepth=0,navigationDepthRenders=0,overviewRenders=0)
 def spawn(name,argv):
  f=(a.out/(name+'.log')).open('xb');logs.append(f);c=subprocess.Popen(argv,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append((name,c));return c
 args=['--config',str(profile),'--context',str(context),'--scheme',a.scheme]
 try:
  with camp_simulation(world,speed_limit=cfg.get('simulation_speed_limit_m_s'),render_near_m=cfg.get('render_near_m'),render_far_m=cfg.get('render_far_m')) as sim:
   sim.use_ros_time=True;sim.navigation_reliable=cfg.get('navigation_reliable',False)
   sim.pace='guided';sim.nav_speed=cfg['max_speed_m_s'];sim.depth_range=cfg.get('navigation_depth_range_m',2.5);initial=sim.read_rgbd();counters['nativeRGB']+=1;counters['nativeDepth']+=1
   warm_path=a.out/'public/startup/rgb.png';warm_path.parent.mkdir(parents=True);write_png(warm_path,initial.rgb)
   warm_frame=dict(schema='v1-public-frame/0.1',runId=ctx['session']+'/startup',streamId=ctx['session']+'/startup',frameIndex=0,imagePath=ctx['session']+'/public/startup/rgb.png',imageSha256=hashlib.sha256(warm_path.read_bytes()).hexdigest(),width=initial.rgb.shape[1],height=initial.rgb.shape[0],capturedAtSimSeconds=initial.time_s)
   warm_started=time.monotonic_ns()
   try:startup=prepare_inference(os.environ['CAMERAMAN_MODEL_SOCKET'],warm_frame,budget_ms=cfg['observation_wall_ms'],ranging_backend=cfg.get('ranging_backend','native_depth'))
   except BaseException as exc:
    (a.out/'INFERENCE-STARTUP.json').write_text(json.dumps(dict(ready=False,simBefore=initial.time_s,simAfter=sim.time_s,error=str(exc),controlStarted=False),indent=2));raise
   (a.out/'INFERENCE-STARTUP.json').write_text(json.dumps(dict(ready=True,simBefore=initial.time_s,simAfter=sim.time_s,startedWallNs=warm_started,finishedWallNs=time.monotonic_ns(),readiness=startup),indent=2))
   assert sim.time_s==initial.time_s,'Startup inference must not advance the control timeline'
   bridge=UnifiedBridge(sim,ctx,profile,a.scheme,a.out);executor.add_node(bridge)
   guard=spawn('guard',[sys.executable,'-B',str(Path(__file__).with_name('guard.py')),*args,'--out',str(a.out/'guard')])
   app=spawn('application',[sys.executable,'-B',str(Path(__file__).with_name('application.py')),*args,'--out',str(a.out)])
   end=time.monotonic()+max(15,cfg.get('planner_init_timeout_s',5.)+5)
   while not (a.out/'APPLICATION-READY.json').exists():
    if app.poll() is not None:raise RuntimeError('Application before READY')
    if time.monotonic()>end:raise TimeoutError('Application READY')
    executor.spin_once(timeout_sec=.02)
   spawn('controller',['ros2','run','nav2_controller','controller_server','--ros-args','--params-file',str(nav),'-r','cmd_vel:=/avoidance/cmd_vel_raw'])
   spawn('collision',['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args','--params-file',str(nav)])
   # A frozen ROS clock must not leave a second lifecycle owner blocked in C++
   # service waits. Lockstep startup drives and verifies these same transitions.
   if not execution_barrier:spawn('lifecycle',['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','--params-file',str(nav)])
   spawn('coordinator',[sys.executable,'-B',str(Path(__file__).with_name('coordinator.py')),*args,'--log',str(a.out/'NAVIGATION.csv')])
   if execution_barrier:
    for _ in range(2):
     boot_observation=bridge.step();counters['physicsSteps']+=8;counters['controlTicks']+=1
     assert bridge.last_record['command_v']==0. and bridge.last_record['command_w']==0.
    wait_navigation_ready(observer,executor,bridge,boot_observation,a.out,counters,seconds=120)
   else:
    end=time.monotonic()+3
    while time.monotonic()<end:executor.spin_once(timeout_sec=.02)
   for folder in ['public/camera','public/overview','public/depth']:(a.out/folder).mkdir(parents=True)
   overview=mujoco.Renderer(sim._backend.model,height=360,width=640);trace=(a.out/'TRACE.jsonl').open('x');capture_log=(a.out/'CAPTURES.jsonl').open('x');index=0;injected=False;clock=time.monotonic()
   paused=False;last_selected_capture_ns=-1
   for tick in range(round((cfg['duration_sim_s']-sim.time_s)*60)):
    if not paused and sim.time_s>=4:
     before=sim.time_s;wall_before=time.monotonic_ns();pause_end=time.monotonic()+1.0
     while time.monotonic()<pause_end:executor.spin_once(timeout_sec=.01)
     (a.out/'ROS-TIME-PAUSE.json').write_text(json.dumps(dict(rosTimeBefore=before,rosTimeAfter=sim.time_s,runtimeElapsedMs=(time.monotonic_ns()-wall_before)/1e6)))
     paused=True
    if time.monotonic()-started>cfg.get('simulation_runtime_limit_s',220.):raise TimeoutError('Finite actual scene budget')
    if sim.time_s>=8 and not injected and a.scenario!='normal':
     target=app if a.scenario=='app-crash' else guard;injections.append(dict(kind=a.scenario,sim=sim.time_s,wall=time.monotonic_ns(),pid=target.pid));os.killpg(target.pid,signal.SIGKILL);injected=True
    for name,child in children:
     expected=injected and (name=='application' and a.scenario=='app-crash' or name=='guard' and a.scenario=='guard-crash')
     if child.poll() is not None and not expected:raise RuntimeError(f'{name} exited {child.returncode}')
    for sub in range(2):
     for _ in range(4):executor.spin_once(timeout_sec=0.)
     obs=bridge.step();counters['physicsSteps']+=8;counters['controlTicks']+=1
    t=sim.time_s
    if (tick+1)%4==0:
     frame=sim.read_rgbd();index+=1;counters['nativeRGB']+=1;counters['nativeDepth']+=1;bridge.publish_depth(obs);bridge.navigation_depth_published_ns=round(obs.time_s*1e9);counters['navigationDepthRenders']+=1;bridge.publish_gimbal(frame);m=bridge.publish_capture(frame)
     png=a.out/'public/camera'/f'{index:04d}.png';write_png(png,frame.rgb);np.save(a.out/'public/depth'/f'{index:04d}.npy',frame.depth_m,allow_pickle=False)
     capture_log.write(json.dumps(dict(index=index,time=t,capture_id=m.capture_id,steady=m.captured_steady_ns,image=str(png.relative_to(a.out)),sha256=hashlib.sha256(png.read_bytes()).hexdigest()))+'\n')
     # Lockstep inference: measured runtime does not advance ROS Time.
     sample_hz=cfg['rgb_2d_hz'] if a.scheme=='rgb_2d' else cfg['native_vision_hz']
     capture_ns=round(frame.time_s*1e9)
     selected=capture_ns>=last_selected_capture_ns+round(1e9/sample_hz)-1
     if selected:last_selected_capture_ns=capture_ns
     if sim.time_s<cfg['stop_sim_s'] and selected and status.get('terminal_stopped')!='True':
      wait_started=time.monotonic();ros_time_at_wait=sim.time_s
      while int(status.get('completed_capture_id','0'))<m.capture_id and status.get('terminal_stopped')!='True':
       if app.poll() is not None:raise RuntimeError('Model application exited during lockstep inference')
       if time.monotonic()-wait_started>30:raise TimeoutError('PROCESS_MODEL_RESULT_WAIT')
       executor.spin_once(timeout_sec=.01)
      assert sim.time_s==ros_time_at_wait
      capture_log.write(json.dumps(dict(kind='lockstep-inference',capture_id=m.capture_id,time=sim.time_s,runtimeWaitMs=(time.monotonic()-wait_started)*1000))+'\n')
    if execution_barrier:execution_barrier.settle(bridge,executor)
    else:
     for _ in range(10):executor.spin_once(timeout_sec=0.)
    truth=sim.truth();r=bridge.last_record;row=dict(t=t,wall=time.monotonic()-clock,x=obs.odometry.x_m,y=obs.odometry.y_m,estimatedV=obs.odometry.forward_speed_m_s,physicalV=truth.axle_forward_speed_m_s,commandV=obs.command.speed_m_s,commandW=obs.command.yaw_rate_rad_s,gateReason=r['reason'],executionState=r['status'],requestId=r['request_id'],plannerState=status.get('state','WAIT_INPUT'),plannerReason=status.get('reason',''),roomContacts=truth.room_contacts,personContacts=truth.person_contacts,worldRobot=list(truth.axle_world_m),worldPerson=[truth.person.x_m,truth.person.y_m]);rows.append(row);trace.write(json.dumps(row)+'\n')
    if (tick+1)%15==0:overview.update_scene(sim._backend.data,'camp_overview',geom_options());write_png(a.out/'public/overview'/f'{(tick+1)//15:04d}.png',overview.render());counters['overviewRenders']+=1
    # No runtime-rate controller in ROS Time mode. ROS/model waits only schedule
    # processes; the simulation publishes advancing /clock only after SDK steps.
    executor.spin_once(timeout_sec=0.)
   trace.close();capture_log.close()
 except BaseException as exc:
  import traceback
  error=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
 finally:
  for name,c in children:
   if c.poll() is None:
    if name=='application':c.send_signal(signal.SIGINT)
    else:os.killpg(c.pid,signal.SIGINT)
  for name,c in children:
   try:code=c.wait(timeout=8)
   except subprocess.TimeoutExpired:os.killpg(c.pid,signal.SIGKILL);code=c.wait(timeout=3)
   expected=bool(injections) and (name=='application' and a.scenario=='app-crash' or name=='guard' and a.scenario=='guard-crash');exits.append(dict(name=name,exit=code,expectedInjectedKill=expected,gone=c.poll() is not None))
   if code!=(-9 if expected else 0) and error is None:error=dict(type='ChildExit',message=f'{name}:{code}')
  if overview:overview.close()
  if bridge:bridge.close();bridge.depth.renderer.close();executor.remove_node(bridge);bridge.destroy_node()
  if execution_barrier:execution_barrier.close()
  executor.shutdown();observer.destroy_node();rclpy.shutdown()
  for f in logs:f.close()
 (a.out/'SERIES.json').write_text(json.dumps(rows));(a.out/'FEEDBACK.json').write_text(json.dumps(feedback));(a.out/'INJECTIONS.json').write_text(json.dumps(injections));result=dict(complete=error is None,error=error,scheme=a.scheme,scenario=a.scenario,context=ctx,configuration=cfg,counters=counters,children=exits,seconds=time.monotonic()-started,nonzeroCommandTicks=sum(bool(r['commandV'] or r['commandW']) for r in rows),scope='Common YOLO/STARK frontend; unchanged two goal backends and shared original navigation; lockstep server engineering sample, not hardware or real-time qualification');(a.out/'RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));return 0 if error is None else 2
if __name__=='__main__':raise SystemExit(main())
