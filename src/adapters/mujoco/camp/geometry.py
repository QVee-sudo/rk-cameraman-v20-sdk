"""Public estimated camera transforms and same-camera depth ROI adapter."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def public_robot(observation,base_from_optical):
    base=np.eye(4)
    base[:3,:3]=Rotation.from_quat(observation.base_in_odom.quaternion_wxyz,scalar_first=True).as_matrix()
    base[:3,3]=observation.base_in_odom.position_m
    T=base@np.asarray(base_from_optical)
    # SDK FLU world -> existing algorithm RUF world: (-y,z,x).
    position=(-T[1,3],T[2,3],T[0,3])
    forward=(-T[1,2],T[2,2],T[0,2])
    camera=dict(zip(('x','y','z'),map(float,position)))
    camera.update(yaw=math.atan2(forward[0],forward[2]),pitch=math.atan2(forward[1],math.hypot(forward[0],forward[2])))
    od=observation.odometry
    world_vx=od.forward_speed_m_s*math.cos(od.yaw_rad)-od.left_speed_m_s*math.sin(od.yaw_rad)
    world_vy=od.forward_speed_m_s*math.sin(od.yaw_rad)+od.left_speed_m_s*math.cos(od.yaw_rad)
    return dict(time=observation.time_s,self=dict(camera=camera,speed=abs(od.forward_speed_m_s),
                velocity=dict(x=-world_vy,y=0.,z=world_vx)),T_odom_from_optical=T.tolist(),
                odometry=dict(x=od.x_m,y=od.y_m,yaw=od.yaw_rad,speed=od.forward_speed_m_s),
                odometryValid=observation.odometry_valid,guards=list(observation.guards),
                imu=dict(acceleration=list(observation.imu.specific_force_m_s2),gyro=list(observation.imu.angular_velocity_rad_s)),
                joints={x.name:x.position_rad for x in observation.joints})


def depth_measurement(depth,K,bbox,camera_pose,capture_time):
    """Frozen center-20%-ROI finite-positive median, public bbox only, no GT pixels."""
    x,y,w,h=map(float,bbox)
    height,width=depth.shape
    left=max(0,int(math.ceil(x+.4*w-.5)))
    right=min(width,int(math.ceil(x+.6*w-.5)))
    top=max(0,int(math.ceil(y+.4*h-.5)))
    bottom=min(height,int(math.ceil(y+.6*h-.5)))
    patch=depth[top:bottom,left:right]
    valid=patch[np.isfinite(patch)&(patch>0)]
    if patch.size==0 or valid.size*2<patch.size:
        return None,dict(valid=False,reason='insufficient-public-roi-depth',roi=[left,top,right,bottom])
    z=float(np.median(valid))
    # YOLO bbox uses pixel edges; SDK K uses integer-valued pixel centers.
    u=x+w/2-.5;v=y+h/2-.5
    vx=(u-float(K[0][2]))/float(K[0][0]);vy=(v-float(K[1][2]))/float(K[1][1])
    # Express the optical ray in the legacy camera-local right/up/forward convention.
    ray=np.array([vx,-vy,1.],dtype=float)
    norm=float(np.linalg.norm(ray));ray/=norm
    measurement=dict(version='1.0',targetId='primary',reference='torso-center',source='sim-sensor',
       timestamp=capture_time,deliveredAt=capture_time,valid=True,invalidReason=None,frame='camera-local-ruf',
       rangeM=z*norm,bearing=dict(zip(('x','y','z'),map(float,ray))),cameraPose=camera_pose,rangeStdDevM=0.)
    return measurement,dict(valid=True,z=z,roi=[left,top,right,bottom],support=int(valid.size),total=int(patch.size),
       semantics='Public bbox central surface proxy; legacy reference enum torso-center does not certify anatomical torso',
       axis='native optical Z metres',pixelConvention='bbox edge center minus 0.5 -> SDK integer-center K')
