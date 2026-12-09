"""Small real MuJoCo SDK + Camp + RGB-D functional check, no ROS or inference."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from world import make_camp_world,camp_simulation,write_png


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--sdk',required=True)
    p.add_argument('--assets',required=True)
    p.add_argument('--out',required=True,type=Path)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    world=make_camp_world(a.sdk,a.assets,a.out/'camp.xml')
    from rk_cameraman_sim import MotionCommand
    import mujoco
    started=time.monotonic()
    states=[]
    captures=[]
    with camp_simulation(world) as sim:
        initial=sim.observation
        for i in range(480):
            t=sim.time_s
            observation=sim.step(MotionCommand(speed_m_s=.12 if .5<=t<2.5 else 0.))
            states.append(dict(t=observation.time_s,x=observation.odometry.x_m,y=observation.odometry.y_m,
                               v=observation.odometry.forward_speed_m_s,guards=list(observation.guards)))
            if i in (24,240,479):
                frame=sim.read_rgbd()
                image=a.out/f'camera-{i:04d}.png'
                write_png(image,frame.rgb)
                np.save(a.out/f'depth-{i:04d}.npy',frame.depth_m,allow_pickle=False)
                captures.append(dict(time=frame.time_s,width=frame.rgb.shape[1],height=frame.rgb.shape[0],
                                     rgb=image.name,sha256=hashlib.sha256(image.read_bytes()).hexdigest(),
                                     finiteDepth=bool(np.isfinite(frame.depth_m).all()),minimumZ=float(np.nanmin(frame.depth_m))))
        overview=mujoco.Renderer(sim._backend.model,height=360,width=640)
        try:
            from rk_cameraman_sim.worlds import geom_options
            overview.update_scene(sim._backend.data,'camp_overview',geom_options())
            write_png(a.out/'camp-overview.png',overview.render())
        finally:
            overview.close()
        final=sim.observation
    checks=dict(clock=abs(final.time_s-4.)<1e-8,actualMotion=max(x['x'] for x in states)>.08,
                noMotorGuards=not any(x['guards'] for x in states),cameraShape=all(x['width']==320 and x['height']==240 for x in captures),
                depthPositive=all(x['finiteDepth'] and x['minimumZ']>0 for x in captures))
    result=dict(passed=all(checks.values()),checks=checks,physicsSteps=480*8,controlTicks=480,
                renderRequests=7,nnForwards=0,seconds=time.monotonic()-started,captures=captures,
                finalSpeed=final.odometry.forward_speed_m_s,scope='Functional 4s low-speed simulation only, no end-to-end navigation qualification')
    (a.out/'STATES.json').write_text(json.dumps(states))
    (a.out/'RESULT.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
    raise SystemExit(0 if result['passed'] else 2)


if __name__=='__main__':
    main()
