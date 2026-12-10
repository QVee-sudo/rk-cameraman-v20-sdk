"""Allow bounded zero-command startup steps so ROS-scheduled maps can publish."""
import json,math,time
from startup_geometry import front_corner_values
from lifecycle_startup import LifecycleStartup

def wait_navigation_ready(node,executor,bridge,observation,out,counters,seconds=120):
    from nav_msgs.msg import OccupancyGrid
    from nav2_msgs.action import FollowPath
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool,Header
    from scipy.spatial.transform import Rotation
    import numpy as np
    from rk_cameraman_nav2.depth_projection import DEPTH_FRAME,point_cloud,stamp,transform
    latest={};subscription=node.create_subscription(OccupancyGrid,'/local_costmap/costmap',lambda m:latest.update(grid=m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    lifecycle_log=(out/'BOOT-LIFECYCLE.jsonl').open('x')
    def record(row):lifecycle_log.write(json.dumps(dict(rosTimeS=bridge.sim.time_s,steadyNs=time.monotonic_ns(),**row))+'\n');lifecycle_log.flush()
    lifecycle=LifecycleStartup(node,['collision_monitor','controller_server'],record);action=ActionClient(node,FollowPath,'/follow_path')
    start=time.monotonic();start_ros=observation.time_s;last_publish=-1.;last_advance=-1.;last_depth=-1.;published=0;depth_count=0;boot_steps=0;clouds=None
    proof=dict(ready=False,startRosTimeS=start_ros,source='Actual zero-command startup steps and lifecycle service readback; preserve unknown; no task before readiness',maximumBootRosTimeS=2.,lifecycleOwner='bounded-lockstep-startup')
    def publish_current(obs,refresh_depth=False):
        nonlocal clouds,last_depth,depth_count,published
        stamp_value=stamp(obs.time_s);header=Header(stamp=stamp_value,frame_id='odom');od=obs.odometry
        yaw=Rotation.from_euler('z',od.yaw_rad);orientation=Rotation.from_quat(np.roll(obs.base_in_odom.quaternion_wxyz,-1))
        transforms=[transform(header,'base_footprint',(od.x_m,od.y_m,0.),yaw),transform(Header(stamp=stamp_value,frame_id='base_footprint'),'base_link',(0.,0.,obs.base_in_odom.position_m[2]),yaw.inv()*orientation)]
        if refresh_depth or clouds is None:
            raw=bridge.depth.render();image,returns,obstacles=bridge.depth.project(raw,obs);depth_count+=1;counters['navigationDepthRenders']+=1;last_depth=obs.time_s
            np.savez_compressed(out/f'BOOT-NAV-DEPTH-{depth_count:03d}.npz',raw_depth=raw,filtered_depth=image)
            depth_header=Header(stamp=stamp_value,frame_id=DEPTH_FRAME);clouds=(point_cloud(depth_header,returns),point_cloud(depth_header,obstacles))
        bridge.clock_pub.publish(Clock(clock=stamp_value));bridge.tf.sendTransform(transforms);bridge.odom_pub.publish(bridge.last_state.odometry);bridge.valid_pub.publish(Bool(data=obs.odometry_valid));bridge.return_pub.publish(clouds[0]);bridge.obstacle_pub.publish(clouds[1]);published+=1
    try:
        publish_current(observation,True)
        while time.monotonic()-start<seconds:
            now=time.monotonic()
            if now-last_publish>=.5:publish_current(observation);last_publish=now
            lifecycle.tick(now)
            executor.spin_once(timeout_sec=.02)
            grid=latest.get('grid');values=front_corner_values(grid,observation.odometry) if grid else [-1,-1]
            active=lifecycle.active and action.server_is_ready()
            if active and all(0<=v<99 for v in values):
                proof.update(ready=True,lifecycleStates=lifecycle.states,followPathServerReady=True,frontCornerMapValues=values,mapStampS=grid.header.stamp.sec+grid.header.stamp.nanosec/1e9);return proof
            # Real zero-command steps also allow ROS-timed startup work to run.
            # Keep a second second for map publication after activation.
            limit=2. if active else 1.
            if bridge.sim.time_s<limit and now-last_advance>=.05:
                for _ in range(2):
                    observation=bridge.step();boot_steps+=1;counters['physicsSteps']+=8;counters['controlTicks']+=1
                    assert bridge.last_record['command_v']==0. and bridge.last_record['command_w']==0.,'No task authorized during startup'
                publish_current(observation,observation.time_s-last_depth>=1/15-1e-9);last_advance=now
        proof.update(lifecycleStates=lifecycle.states,followPathServerReady=action.server_is_ready(),frontCornerMapValues=values)
        raise TimeoutError('NAVIGATION_STARTUP_NOT_READY:'+json.dumps(proof))
    finally:
        proof.update(rosTimeS=bridge.sim.time_s,runtimeElapsedS=time.monotonic()-start,sameSampleOrNewSamplePublishes=published,newDepthRenders=depth_count,additionalZeroCommandSDKSteps=boot_steps)
        (out/'BOOT-READY.json').write_text(json.dumps(proof,indent=2))
        if latest.get('grid'):
            g=latest['grid'];(out/'BOOT-MAP.json').write_text(json.dumps(dict(width=g.info.width,height=g.info.height,resolution=g.info.resolution,origin=[g.info.origin.position.x,g.info.origin.position.y],stampS=g.header.stamp.sec+g.header.stamp.nanosec/1e9,data=list(g.data))))
        node.destroy_subscription(subscription)
        lifecycle.close(node);lifecycle_log.close()
        action.destroy()
