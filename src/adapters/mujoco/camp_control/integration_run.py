"""P27 multiprocess perception/core, independent guard, Nav2 and final SDK gate."""
import argparse,hashlib,json,math,os,signal,subprocess,sys,time,uuid
from pathlib import Path
from dataclasses import replace
import numpy as np
import yaml,mujoco,rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from geometry_msgs.msg import Vector3
from rk_cameraman_sim.worlds import geom_options
from rk_cameraman_nav2.mujoco_bridge import make_world
ROOT=Path(__file__).resolve().parents[4]
sys.path.append(str(ROOT/'src/adapters/mujoco/camp'));sys.path.append(str(ROOT/'src/adapters/ros2/motion_control'))
from world import make_camp_world,camp_simulation,write_png
from geometry import public_robot
from bridge import LeasedMuJoCoBridge
def model_request(row):
    import socket
    connection=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);connection.settimeout(15)
    try:
        connection.connect(os.environ['CAMERAMAN_MODEL_SOCKET']);connection.sendall((json.dumps(row)+'\n').encode());reply=json.loads(connection.makefile('rb').readline(65536))
    finally:connection.close()
    return reply
def main():
    p=argparse.ArgumentParser();p.add_argument('--sdk',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--scenario',choices=['normal','app-crash','guard-crash'],required=True);a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False);ctx=dict(sessionId=a.out.name,epoch=1,bootId=uuid.uuid4().hex);config=a.out/'context.json';config.write_text(json.dumps(ctx));model_request({'op':'reset'})
    world=make_world(str(make_camp_world(a.sdk,ROOT/'maps/mujoco/camp-v2',a.out/'camp.xml')),'flat',a.out)
    params=yaml.safe_load((a.sdk/'ros2/rk_cameraman_nav2/config/nav2_params.yaml').read_text());params['controller_server']['ros__parameters']['FollowPath'].update(max_vel_x=.20,max_speed_xy=.20,max_vel_theta=.35)
    nav_config=a.out/'nav2.yaml';nav_config.write_text(yaml.safe_dump(params,sort_keys=False))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);observer=Node('p27_recording_observer');executor=SingleThreadedExecutor();executor.add_node(observer)
    feedback=[];last_status={};observer.create_subscription(String,'/motion/feedback',lambda msg:feedback.append(json.loads(msg.data)),64)
    observer.create_subscription(String,'/shooting/application_status',lambda msg:last_status.update(json.loads(msg.data)),16)
    children=[];logs=[];exits=[];error=None;bridge=None;overview=None;rows=[];injections=[];captures=[]
    counters=dict(physicsSteps=0,controlTicks=0,nativeRGB=0,nativeDepth=0,navigationDepthRenders=0,overviewRenders=0)
    def spawn(name,cmd):
        log=(a.out/(name+'.log')).open('xb');logs.append(log);child=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append((name,child));return child
    started=time.monotonic()
    try:
      with camp_simulation(world) as sim:
        sim.pace='guided';sim.nav_speed=.20;sim.depth_range=2.50;sim.read_rgbd();counters['nativeRGB']+=1;counters['nativeDepth']+=1
        bridge=LeasedMuJoCoBridge(sim,ctx,a.out,gimbal_rgb=True);executor.add_node(bridge)
        robot_pub=bridge.create_publisher(String,'/shooting/robot_state',32);meta_pub=bridge.create_publisher(String,'/shooting/capture_meta',4);gimbal=[0.,0.]
        bridge.create_subscription(Vector3,'/shooting/gimbal',lambda msg:gimbal.__setitem__(slice(None),[msg.x,msg.y]),1)
        guard=spawn('guard',[sys.executable,'-B',str(ROOT/'src/adapters/ros2/motion_control/guard.py'),'--context',str(config),'--out',str(a.out/'guard')])
        spawn('controller',['ros2','run','nav2_controller','controller_server','--ros-args','--params-file',str(nav_config),'-r','cmd_vel:=/avoidance/cmd_vel_raw'])
        spawn('collision',['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args','--params-file',str(nav_config)])
        spawn('lifecycle',['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','--params-file',str(nav_config)])
        spawn('coordinator',[sys.executable,'-B',str(ROOT/'src/adapters/ros2/motion_control/coordinator.py'),'--context',str(config),'--log',str(a.out/'NAVIGATION.csv')])
        app=spawn('application',[sys.executable,'-B',str(ROOT/'src/adapters/mujoco/camp_control/application.py'),'--payload',str(ROOT),'--out',str(a.out),'--context',str(config),'--scenario','normal'])
        until=time.monotonic()+12
        while not (a.out/'APPLICATION-READY.json').exists():
            if app.poll() is not None:raise RuntimeError('Application failed before READY')
            if time.monotonic()>until:raise TimeoutError('Application READY')
            executor.spin_once(timeout_sec=.02)
        until=time.monotonic()+3
        while time.monotonic()<until:executor.spin_once(timeout_sec=.02)
        (a.out/'public/camera').mkdir(parents=True);(a.out/'public/overview').mkdir();(a.out/'private').mkdir()
        trace=(a.out/'private/PHYSICS.jsonl').open('x');capture_log=(a.out/'CAPTURES.jsonl').open('x');overview=mujoco.Renderer(sim._backend.model,height=360,width=640)
        clock_start=time.monotonic();deadline=clock_start;injected=False;index=0
        for tick in range(720):
            if time.monotonic()-started>200:raise TimeoutError('Finite scene wall deadline')
            if sim.time_s>=8 and not injected and a.scenario!='normal':
                target=app if a.scenario=='app-crash' else guard;injections.append(dict(kind=a.scenario,simNs=round(sim.time_s*1e9),monoNs=time.monotonic_ns(),pid=target.pid));os.killpg(target.pid,signal.SIGKILL);injected=True
            for name,child in children:
                expected=injected and (name=='application' and a.scenario=='app-crash' or name=='guard' and a.scenario=='guard-crash')
                if child.poll() is not None and not expected:raise RuntimeError(f'{name} exited unexpectedly: {child.returncode}')
            for substep in range(2):
                for _ in range(4):executor.spin_once(timeout_sec=0.)
                bridge.command=replace(bridge.command,gimbal_yaw_rad=gimbal[0],gimbal_pitch_rad=gimbal[1]);obs=bridge.step();counters['physicsSteps']+=8;counters['controlTicks']+=1
                state=public_robot(obs,sim._camera._extrinsics(obs.joints));state.update(runId=a.out.name,epoch=1);robot_pub.publish(String(data=json.dumps(state)))
            t=sim.time_s
            if (tick+1)%4==0:
                frame=sim.read_rgbd();assert abs(frame.time_s-t)<1e-8;index+=1;counters['nativeRGB']+=1;counters['nativeDepth']+=1
                bridge.publish_depth(obs);counters['navigationDepthRenders']+=1;bridge.publish_gimbal(frame)
                png=a.out/'public/camera'/f'{index:04d}.png';write_png(png,frame.rgb);depth=a.out/'public/depth'/f'{index:04d}.npy';np.save(depth,frame.depth_m,allow_pickle=False)
                camera=public_robot(obs,frame.base_from_optical)
                meta=dict(runId=a.out.name,epoch=1,stampNs=round(t*1e9),time=t,K=frame.intrinsics.tolist(),cameraPose=camera['self']['camera'],T_odom_from_optical=camera['T_odom_from_optical'],
                    depthPath=str(depth),nativeCaptureIndex=index,nativePhysicsStep=obs.step_index,rgbRawSHA=hashlib.sha256(frame.rgb.tobytes()).hexdigest(),imageSHA=hashlib.sha256(png.read_bytes()).hexdigest(),
                    image=str(png.relative_to(a.out)),depth=str(depth.relative_to(a.out)))
                meta_pub.publish(String(data=json.dumps(meta)));capture_log.write(json.dumps(meta)+'\n');captures.append(meta)
            for _ in range(10):executor.spin_once(timeout_sec=0.)
            truth=sim.truth();sdk=bridge.last_snapshot;od=obs.odometry
            row=dict(t=t,wall=time.monotonic()-clock_start,x=od.x_m,y=od.y_m,estimatedV=od.forward_speed_m_s,physicalV=truth.axle_forward_speed_m_s,
                commandV=obs.command.speed_m_s,commandW=obs.command.yaw_rate_rad_s,gateReason=sdk['gateReason'],executionState=sdk['executionState'],requestId=sdk['requestId'],
                expiresSimNs=sdk['expiresSimNs'],expiresMonoNs=sdk['expiresMonoNs'],decisionSimNs=sdk['decisionSimNs'],decisionMonoNs=sdk['decisionMonoNs'],
                plannerState=last_status.get('state','WAIT_INPUT'),plannerReason=last_status.get('reason','awaiting-process'),sourceAgeMs=last_status.get('sourceAgeMs',{}),
                roomContacts=truth.room_contacts,personContacts=truth.person_contacts,worldRobot=list(truth.axle_world_m),worldPerson=[truth.person.x_m,truth.person.y_m])
            rows.append(row);trace.write(json.dumps(row)+'\n')
            if (tick+1)%15==0:
                overview.update_scene(sim._backend.data,'camp_overview',geom_options());write_png(a.out/'public/overview'/f'{(tick+1)//15:04d}.png',overview.render());counters['overviewRenders']+=1
            deadline+=1/60;pause=deadline-time.monotonic()
            if pause>0:time.sleep(pause)
            elif pause<-.10:deadline=time.monotonic()
        trace.close();capture_log.close()
    except BaseException as exc:
        import traceback
        error=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
    finally:
        for name,child in children:
            if child.poll() is None:
                if name=='application':child.send_signal(signal.SIGINT)
                else:os.killpg(child.pid,signal.SIGINT)
        for name,child in children:
            try:code=child.wait(timeout=6)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);code=child.wait(timeout=3)
            expected_kill=(name=='application' and a.scenario=='app-crash' or name=='guard' and a.scenario=='guard-crash') and bool(injections)
            exits.append(dict(name=name,exitCode=code,gone=child.poll() is not None,expectedInjectedKill=expected_kill))
            if code!=(-9 if expected_kill else 0) and error is None:error=dict(type='ChildExit',message=f'{name}: {code}')
        if overview:overview.close()
        if bridge:bridge.close_gate();bridge.depth.renderer.close();executor.remove_node(bridge);bridge.destroy_node()
        executor.shutdown();observer.destroy_node();rclpy.shutdown()
        for log in logs:log.close()
    (a.out/'SERIES.json').write_text(json.dumps(rows));(a.out/'FEEDBACK.json').write_text(json.dumps(feedback));(a.out/'INJECTIONS.json').write_text(json.dumps(injections))
    result=dict(complete=error is None,error=error,scenario=a.scenario,counters=counters,children=exits,durationWall=time.monotonic()-started,
        simulatedSeconds=rows[-1]['t'] if rows else 0,nonzeroCommandTicks=sum(r['commandV']!=0 or r['commandW']!=0 for r in rows),context=ctx,
        scope='Actual frozen visual/core/Nav2/SDK chain with independent two-clock drive leases; no hardware/real-time or improved algorithm claim')
    (a.out/'RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));return 0 if error is None else 2
if __name__=='__main__':raise SystemExit(main())
