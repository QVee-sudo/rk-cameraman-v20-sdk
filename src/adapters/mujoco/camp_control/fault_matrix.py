"""Actual ROS processes + actual SDK physics; declared scripted engineering inputs."""
import argparse,json,os,signal,subprocess,sys,time,uuid
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'src/adapters/mujoco/camp'));sys.path.insert(0,str(ROOT/'src/adapters/ros2/motion_control'))
from world import make_camp_world,camp_simulation
from bridge import LeasedMuJoCoBridge
from rk_cameraman_nav2.mujoco_bridge import make_world
from rk_cameraman_nav2.depth_projection import stamp
CASES=['normal-stop','outage','delayed','out-of-order','duplicate','mutated','producer-crash','guard-crash','candidate-crash','feedback-drop','feedback-invalid','clock-rewind','reset']
def main():
    p=argparse.ArgumentParser();p.add_argument('--sdk',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--cases',nargs='+',default=CASES);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    world=make_world(str(make_camp_world(a.sdk,ROOT/'maps/mujoco/camp-v2',a.out/'camp.xml')),'flat',a.out)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);observer=Node('engineering_observer');executor=SingleThreadedExecutor();executor.add_node(observer)
    feedback=[];observer.create_subscription(String,'/motion/feedback',lambda msg:feedback.append(json.loads(msg.data)),64)
    injector=observer.create_publisher(Clock,'/clock',1);late_pub=observer.create_publisher(String,'/shooting/motion_request',8)
    results=[];all_children=[];bridge=None;failure=None
    try:
      with camp_simulation(world) as sim:
        sim.pace='guided';sim.nav_speed=.20;sim.depth_range=2.50
        for case in a.cases:
          if case not in CASES:raise ValueError('Unregistered case')
          out=a.out/case;out.mkdir();ctx=dict(sessionId='p27-matrix-'+case,epoch=1,bootId=uuid.uuid4().hex);cfg=out/'context.json';cfg.write_text(json.dumps(ctx));sim.reset()
          if bridge is None:bridge=LeasedMuJoCoBridge(sim,ctx,out);executor.add_node(bridge)
          else:bridge.reset_context(ctx);bridge.feedback_mode='normal'
          # One persistent SDK audit, contexts tag every record. Only the first path owns it.
          children=[];logs=[]
          def spawn(role):
            suffix=role+'-'+str(len(children));log=(out/(suffix+'.log')).open('xb');logs.append(log)
            if role=='guard':cmd=[sys.executable,'-B',str(ROOT/'src/adapters/ros2/motion_control/guard.py'),'--context',str(cfg),'--out',str(out/suffix)]
            else:cmd=[sys.executable,'-B',str(ROOT/'src/adapters/ros2/motion_control/fixture.py'),'--context',str(cfg),'--role',role,'--case',case,'--out',str(out/(suffix+'.jsonl'))]
            child=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append((role,child));return child
          guard=spawn('guard');producer=spawn('producer');candidate=spawn('candidate')
          # Begin simulated time only after all three independent roles have initialized.
          ready=[out/'guard-0/READY.json',out/'producer-1.ready',out/'candidate-2.ready'];until=time.monotonic()+12
          while not all(f.exists() for f in ready):
            if any(c.poll() is not None for _,c in children):raise RuntimeError('Fixture child before READY')
            if time.monotonic()>until:raise TimeoutError('Fixture readiness')
            executor.spin_once(timeout_sec=.01)
          until=time.monotonic()+1
          while time.monotonic()<until:executor.spin_once(timeout_sec=.01)
          injected=False;restarted=False;events=[];rows=[];deadline=time.monotonic();begin=deadline
          for tick in range(960):
            t=sim.time_s
            if t>=4 and not injected:
              event=dict(type=case,simNs=round(t*1e9),monoNs=time.monotonic_ns());events.append(event);injected=True
              target={'producer-crash':producer,'guard-crash':guard,'candidate-crash':candidate}.get(case)
              if target and target.poll() is None:os.killpg(target.pid,signal.SIGKILL)
              if case=='feedback-drop':bridge.feedback_mode='drop'
              if case=='feedback-invalid':bridge.feedback_mode='invalid'
              if case=='clock-rewind':injector.publish(Clock(clock=stamp(1.)))
              if case=='reset':
                old=ctx;new=dict(sessionId=ctx['sessionId'],epoch=2,bootId=uuid.uuid4().hex);bridge.reset_context(new);ctx=new
                if guard.poll() is None:os.killpg(guard.pid,signal.SIGINT);guard.wait(timeout=5)
                cfg2=out/'context-reset.json';cfg2.write_text(json.dumps(new));cfg=cfg2;guard=spawn('guard')
                event['newContext']=new;event['oldContext']=old
            if case=='clock-rewind' and 4<=t<4.1:injector.publish(Clock(clock=stamp(1.)))
            if case=='reset' and t>=5 and not restarted:
              for child in [producer,candidate]:
                if child.poll() is None:os.killpg(child.pid,signal.SIGINT);child.wait(timeout=5)
              producer=spawn('producer');candidate=spawn('candidate');restarted=True;events.append(dict(type='NEW_CONTEXT_PRODUCER_RESTART',simNs=round(t*1e9),monoNs=time.monotonic_ns(),context=ctx))
            for _ in range(5):executor.spin_once(timeout_sec=0.)
            obs=bridge.step();truth=sim.truth();state=bridge.last_snapshot
            rows.append(dict(simNs=round(obs.time_s*1e9),monoNs=state['monoNs'],context=ctx,commandV=obs.command.speed_m_s,commandW=obs.command.yaw_rate_rad_s,
                estimatedV=obs.odometry.forward_speed_m_s,estimatedValid=obs.odometry_valid,physicalV=truth.axle_forward_speed_m_s,
                physicalXY=list(truth.axle_world_m[:2]),roomContacts=truth.room_contacts,personContacts=truth.person_contacts,
                gateReason=state['gateReason'],requestId=state['requestId'],expiresSimNs=state['expiresSimNs'],expiresMonoNs=state['expiresMonoNs'],
                decisionSimNs=state['decisionSimNs'],decisionMonoNs=state['decisionMonoNs']))
            for _ in range(3):executor.spin_once(timeout_sec=0.)
            deadline+=1/120;pause=deadline-time.monotonic()
            if pause>0:time.sleep(pause)
            elif pause<-.05:deadline=time.monotonic()
          exits=[]
          for role,child in children:
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
          for role,child in children:
            try:code=child.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);code=child.wait(timeout=3)
            exits.append(dict(role=role,code=code,gone=child.poll() is not None))
          for log in logs:log.close()
          (out/'TRACE.json').write_text(json.dumps(rows));(out/'INJECTIONS.json').write_text(json.dumps(events));(out/'FEEDBACK.json').write_text(json.dumps([x for x in feedback if x['context']['sessionId']=='p27-matrix-'+case]))
          result=dict(case=case,complete=True,seconds=time.monotonic()-begin,physicsSteps=960*8,nonzeroCommandSteps=sum(r['commandV']!=0 or r['commandW']!=0 for r in rows),
            children=exits,scope='ENGINEERING_SCRIPT_INPUTS_WITH_REAL_ROS_AND_MUJOCO_NOT_VISUAL_ALGORITHM_EFFECT')
          (out/'RESULT.json').write_text(json.dumps(result,indent=2));results.append(result);all_children.extend(exits);print(json.dumps(result),flush=True)
    except BaseException as exc:
      import traceback
      failure=dict(type=type(exc).__name__,error=str(exc),traceback=traceback.format_exc())
      for _,child in locals().get('children',[]):
        if child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
    finally:
      if bridge:bridge.close_gate();bridge.depth.renderer.close();executor.remove_node(bridge);bridge.destroy_node()
      executor.shutdown();observer.destroy_node();rclpy.shutdown()
    result=dict(complete=failure is None,cases=results,error=failure,newNN=0,renderCalls=0,physicsSteps=sum(r['physicsSteps'] for r in results))
    (a.out/'RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));return 0 if failure is None else 2
if __name__=='__main__':raise SystemExit(main())
