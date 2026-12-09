"""Owned, finite ROS 2 + Nav2 + current shooting core + actual Camp MuJoCo run."""
import argparse
from dataclasses import replace
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import yaml
import mujoco
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from geometry_msgs.msg import Vector3
from rk_cameraman_sim import MotionCommand
from rk_cameraman_sim.worlds import geom_options
from rk_cameraman_nav2.mujoco_bridge import MuJoCoBridge,make_world
from rk_cameraman_nav2.depth_projection import stamp
from world import make_camp_world,camp_simulation,write_png
from geometry import public_robot
from application import ShootingApplication


def model_request(row):
    import socket
    connection=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);connection.settimeout(10)
    try:
        connection.connect(os.environ.get('CAMERAMAN_MODEL_SOCKET','/work/model.sock'));connection.sendall((json.dumps(row)+'\n').encode())
        with connection.makefile('rb') as f:reply=json.loads(f.readline(65536))
    finally:connection.close()
    return reply


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--payload',type=Path,required=True);p.add_argument('--sdk',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--scenario',choices=['normal','vision-outage'],required=True)
    p.add_argument('--duration',type=float,default=12.);p.add_argument('--capture-start',type=float,default=2.)
    p.add_argument('--stop-at',type=float,default=9.);p.add_argument('--cut-at',type=float,default=6.)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    if not (0<=a.capture_start<a.stop_at<a.duration<=12 and 0<a.cut_at<a.duration):raise ValueError('Finite registered scenario timing required')
    run_id=a.out.name
    model_request({'op':'reset'})
    world=make_camp_world(a.sdk,a.payload/'maps/mujoco/camp-v2',a.out/'camp.xml')
    # Reuse the team's world adapter: fixed navigation camera and robot render mask.
    world=make_world(str(world),'flat',a.out)
    params=yaml.safe_load((a.sdk/'ros2/rk_cameraman_nav2/config/nav2_params.yaml').read_text())
    controller=params['controller_server']['ros__parameters']['FollowPath']
    controller.update(max_vel_x=.20,max_speed_xy=.20,max_vel_theta=.35)
    config=a.out/'nav2.yaml';config.write_text(yaml.safe_dump(params,sort_keys=False))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    processes=[];logs=[];app=None;bridge=None;executor=None;overview=None
    started=time.monotonic();rows=[];capture_rows=[];error=None;children=[]
    counters=dict(physicsSteps=0,controlTicks=0,nativeRGB=0,nativeDepth=0,overviewRenders=0)
    def spawn(name,command):
        log=(a.out/(name+'.log')).open('xb');logs.append(log)
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((name,child));return child
    commands=[('controller',['ros2','run','nav2_controller','controller_server','--ros-args','--params-file',str(config),'-r','cmd_vel:=/avoidance/cmd_vel_raw']),
      ('collision',['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args','--params-file',str(config)]),
      ('lifecycle',['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','--params-file',str(config)]),
      ('coordinator',[sys.executable,'-B','-m','rk_cameraman_nav2.avoidance_coordinator','--reference','external','--pace','guided','--nav-speed','.20','--log',str(a.out/'NAVIGATION.csv')])]
    try:
        with camp_simulation(world) as sim:
            sim.pace='guided';sim.nav_speed=.20;sim.depth_range=2.50
            # Prime the SDK camera at t=0 so subsequent 15Hz capture times align.
            frame0=sim.read_rgbd();counters['nativeRGB']+=1;counters['nativeDepth']+=1
            bridge=MuJoCoBridge(sim,gimbal_rgb=True)
            state_pub=bridge.create_publisher(String,'/shooting/robot_state',32)
            capture_pub=bridge.create_publisher(String,'/shooting/capture_meta',4)
            gimbal_goal=[0.,0.]
            bridge.create_subscription(Vector3,'/shooting/gimbal',lambda msg:gimbal_goal.__setitem__(slice(None),[msg.x,msg.y]),1)
            app=ShootingApplication(a.payload,a.out,run_id,a.scenario,a.capture_start,a.stop_at,a.cut_at)
            executor=SingleThreadedExecutor();executor.add_node(bridge);executor.add_node(app)
            for name,command in commands:spawn(name,command)
            # Allow ROS graph/lifecycle discovery before advancing the simulation clock.
            until=time.monotonic()+4
            while time.monotonic()<until:executor.spin_once(timeout_sec=.02)
            overview=mujoco.Renderer(sim._backend.model,height=360,width=640)
            over_dir=a.out/'public/overview';over_dir.mkdir(parents=True)
            camera_dir=a.out/'public/camera';camera_dir.mkdir()
            private=a.out/'private';private.mkdir()
            trace=(private/'PHYSICS.jsonl').open('x')
            camera_log=(a.out/'CAPTURES.jsonl').open('x')
            native_index=0;deadline=time.monotonic();scene_started=deadline
            for tick in range(round(a.duration*60)):
                if time.monotonic()-started>180:raise TimeoutError('Scenario wall deadline')
                for name,child in processes:
                    if child.poll() is not None:raise RuntimeError(f'{name} exited {child.returncode}')
                for substep in range(2):
                    # Continue balance and braking even after the upper path is revoked.
                    bridge.command=replace(bridge.command,gimbal_yaw_rad=gimbal_goal[0],gimbal_pitch_rad=gimbal_goal[1])
                    observation=bridge.step();counters['controlTicks']+=1;counters['physicsSteps']+=8
                    ext=sim._camera._extrinsics(observation.joints)
                    state=public_robot(observation,ext);state.update(runId=run_id,epoch=1)
                    state_pub.publish(String(data=json.dumps(state)))
                t=sim.time_s
                if (tick+1)%4==0:
                    frame=sim.read_rgbd()
                    if abs(frame.time_s-t)>1e-8:raise RuntimeError('Camera capture is not current SDK step')
                    counters['nativeRGB']+=1;counters['nativeDepth']+=1
                    bridge.publish_depth(observation)
                    # Navigation depth is a distinct fixed camera render, not the gimbal depth.
                    bridge.publish_gimbal(frame)
                    counters.setdefault('navigationDepthRenders',0);counters['navigationDepthRenders']+=1
                    native_index+=1
                    png=camera_dir/f'{native_index:04d}.png';write_png(png,frame.rgb)
                    depth=a.out/'public/depth'/f'{native_index:04d}.npy';np.save(depth,frame.depth_m,allow_pickle=False)
                    camera_state=public_robot(observation,frame.base_from_optical)
                    ns=round(frame.time_s*10**9)
                    meta=dict(runId=run_id,epoch=1,stampNs=ns,time=frame.time_s,K=frame.intrinsics.tolist(),
                      cameraPose=camera_state['self']['camera'],T_odom_from_optical=camera_state['T_odom_from_optical'],
                      depthPath=str(depth),nativeCaptureIndex=native_index,nativePhysicsStep=observation.step_index,
                      rgbRawSHA=hashlib.sha256(frame.rgb.tobytes()).hexdigest(),imageSHA=hashlib.sha256(png.read_bytes()).hexdigest(),
                      image=str(png.relative_to(a.out)),depth=str(depth.relative_to(a.out)))
                    capture_pub.publish(String(data=json.dumps(meta)));camera_log.write(json.dumps(meta)+'\n');capture_rows.append(meta)
                for _ in range(14):executor.spin_once(timeout_sec=0.)
                reply=app.tick(t)
                for _ in range(4):executor.spin_once(timeout_sec=0.)
                truth=sim.truth();od=observation.odometry
                row=dict(t=t,wall=time.monotonic()-scene_started,x=od.x_m,y=od.y_m,yaw=od.yaw_rad,v=od.forward_speed_m_s,
                  vTruth=truth.axle_forward_speed_m_s,commandV=observation.command.speed_m_s,commandW=observation.command.yaw_rate_rad_s,
                  roomContacts=truth.room_contacts,personContacts=truth.person_contacts,
                  plannerState=reply['state'],plannerReason=reply['reason'],sourceAgeMs=reply['sourceAgeMs'],
                  referenceSequence=reply['effectiveReference']['sequence'] if reply.get('effectiveReference') else None)
                rows.append(row)
                trace.write(json.dumps(row|{'worldRobot':list(truth.axle_world_m),'worldPerson':[truth.person.x_m,truth.person.y_m]})+'\n')
                if (tick+1)%15==0:
                    overview.update_scene(sim._backend.data,'camp_overview',geom_options())
                    write_png(over_dir/f'{(tick+1)//15:04d}.png',overview.render());counters['overviewRenders']+=1
                deadline+=1/60
                pause=deadline-time.monotonic()
                if pause>0:time.sleep(pause)
                elif pause<-.10:deadline=time.monotonic()
            trace.close();camera_log.close()
    except Exception as exc:
        import traceback
        error=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
    finally:
        if app is not None:
            try:app.close()
            except Exception as exc:error=error or dict(type=type(exc).__name__,message=str(exc))
        if overview is not None:overview.close()
        if bridge is not None:
            bridge.depth.renderer.close();bridge.destroy_node()
        if executor is not None:executor.shutdown()
        if rclpy.ok():rclpy.shutdown()
        for name,child in processes:
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        for name,child in processes:
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
            children.append(dict(name=name,exitCode=child.returncode,gone=child.poll() is not None))
        for log in logs:log.close()
    (a.out/'SERIES.json').write_text(json.dumps(rows))
    stop=a.cut_at if a.scenario=='vision-outage' else a.stop_at
    quiet_start=None;quiet_at=None
    for row in rows:
        if row['t']<stop:continue
        if abs(row['vTruth'])<=.025:
            if quiet_start is None:quiet_start=row['t']
            if row['t']-quiet_start>=.5-1e-8 and quiet_at is None:quiet_at=row['t']
        else:quiet_start=None
    result=dict(complete=error is None,scenario=a.scenario,error=error,counters=counters,children=children,
      durationWall=time.monotonic()-started,simSeconds=rows[-1]['t'] if rows else 0,registeredTiming=dict(captureStart=a.capture_start,stopAt=a.stop_at,cutAt=a.cut_at,duration=a.duration),
      actualTravelM=math.hypot(rows[-1]['x'],rows[-1]['y']) if rows else None,
      positiveMotionTicks=sum(x['commandV']>0 for x in rows),referenceTicks=sum(x['referenceSequence'] is not None for x in rows),
      roomContactTicks=sum(x['roomContacts']>0 for x in rows),personContactTicks=sum(x['personContacts']>0 for x in rows),
      stopRequestedAt=stop,stopConfirmedAt=quiet_at,stopLatencySeconds=quiet_at-stop if quiet_at is not None else None,
      scope='Single simulated person, current frozen U0 6m reference, conservative camp collisions, no hard-real-time or hardware claim')
    (a.out/'RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
    return 0 if error is None and all(x['gone'] for x in children) else 2


if __name__=='__main__':raise SystemExit(main())
