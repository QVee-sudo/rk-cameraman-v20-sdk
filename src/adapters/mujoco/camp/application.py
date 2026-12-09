"""ROS-facing current-core adapter. Subscribes public camera/robot DTOs, publishes paths."""
import concurrent.futures
import hashlib
import json
import math
import os
from pathlib import Path as FilePath
import select
import socket
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,Vector3
from nav_msgs.msg import Path
from sensor_msgs.msg import Image
from std_msgs.msg import Header,String
from rk_cameraman_nav2.depth_projection import stamp
from world import write_png
from geometry import depth_measurement
from reference_gate import effective_reference


class JsonPlanner:
    def __init__(self,payload,out,context):
        self.log=(out/'planner.stderr').open('xb')
        self.process=subprocess.Popen([os.environ.get('CAMERAMAN_NODE','/opt/node-v22.16.0-linux-x64/bin/node'),str(payload/'src/adapters/mujoco/camp/planner.mjs')],
          stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log)
        self.request(dict(op='init',context=context,delays=dict(odometry=20,imu=10,vision=40)))
    def request(self,row):
        self.process.stdin.write((json.dumps(row,allow_nan=False)+'\n').encode());self.process.stdin.flush()
        if not select.select([self.process.stdout],[],[],5)[0]:raise TimeoutError('Planner response')
        raw=self.process.stdout.readline(1024*1024)
        if not raw or not raw.endswith(b'\n'):raise RuntimeError('Planner EOF/oversize')
        reply=json.loads(raw)
        if not reply.get('ok'):raise RuntimeError(reply)
        return reply
    def close(self):
        try:
            self.request(dict(op='close'));self.process.stdin.close();self.process.wait(timeout=5)
        finally:
            if self.process.poll() is None:self.process.kill();self.process.wait(timeout=3)
            self.log.close()


class ShootingApplication(Node):
    def __init__(self,payload,out,run_id,scenario,capture_start=2.,stop_at=9.,cut_at=None):
        super().__init__('shooting_application')
        self.payload,self.out,self.run_id,self.scenario=payload,out,run_id,scenario
        self.source_context=dict(sessionId=run_id,epoch=1)
        self.planner=JsonPlanner(payload,out,self.source_context)
        self.paths=self.create_publisher(Path,'/avoidance/reference_path',1)
        self.gimbals=self.create_publisher(Vector3,'/shooting/gimbal',1)
        self.create_subscription(String,'/shooting/robot_state',self.robot,32)
        self.create_subscription(String,'/shooting/capture_meta',self.metadata,4)
        self.create_subscription(Image,'/gimbal_rgb/image',self.image,qos_profile_sensor_data)
        self.messages=[];self.sensor_seq=0;self.vision_seq=0;self.metas={};self.images={}
        self.current_robot=None;self.last_reference=None;self.last_path_signature=None;self.last_view=None
        self.pool=concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.future=None;self.pending=None;self.model_index=0;self.dropped_images=0;self.model_errors=[]
        self.vision_rows=[];self.planner_rows=[];self.public_frames=[];self.capture_start=capture_start;self.stop_at=stop_at;self.cut_at=(6. if cut_at is None else cut_at) if scenario=='vision-outage' else None
        self.clock=0.;self.last_state_stamp=-1.;self.last_vision_stamp=-1.;self.references_published=0
        self.rgb=out/'public/rgb';self.rgb.mkdir(parents=True)
        (out/'public/depth').mkdir()
        self.results=(out/'VISION.jsonl').open('x')
        self.core_log=(out/'PLANNER.jsonl').open('x')
        self.messages_log=(out/'INPUT-MESSAGES.jsonl').open('x')
    def robot(self,msg):
        row=json.loads(msg.data)
        if row.get('runId')!=self.run_id or row.get('epoch')!=1:return
        self.current_robot=row
        self.sensor_seq+=1;sampled=int(math.floor(row['time']*1000+1e-7))
        if sampled<self.last_state_stamp:return
        self.last_state_stamp=sampled
        self.messages.extend([dict(channelId='odometry',seq=self.sensor_seq,sampledAtMs=sampled,payload=row),
                              dict(channelId='imu',seq=self.sensor_seq,sampledAtMs=sampled,payload=row['imu'])])
        self.messages=self.messages[-128:]
    def metadata(self,msg):
        row=json.loads(msg.data)
        if row.get('runId')!=self.run_id or row.get('epoch')!=1:return
        self.metas[row['stampNs']]=row;self.join(row['stampNs'])
        while len(self.metas)>4:self.metas.pop(next(iter(self.metas)))
    def image(self,msg):
        key=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if msg.encoding!='rgb8':raise ValueError('RGB8 source required')
        rgb=np.frombuffer(bytes(msg.data),dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
        self.images[key]=rgb;self.join(key)
        while len(self.images)>4:self.images.pop(next(iter(self.images)))
    def join(self,key):
        if key not in self.images or key not in self.metas:return
        meta=self.metas.pop(key);rgb=self.images.pop(key)
        if meta['time']<self.capture_start or meta['time']>=self.stop_at:return
        if self.cut_at is not None and meta['time']>=self.cut_at:return
        packet=(rgb,meta)
        if self.future is None:self.start_model(packet)
        else:
            if self.pending is not None:self.dropped_images+=1
            self.pending=packet
    def start_model(self,packet):
        rgb,meta=packet
        index=self.model_index;self.model_index+=1
        if index>=130:raise RuntimeError('Per-shot image budget')
        self.future=self.pool.submit(self.process_model,rgb,meta,index)
    def process_model(self,rgb,meta,index):
        if hashlib.sha256(rgb.tobytes()).hexdigest()!=meta['rgbRawSHA']:
            raise ValueError('ROS image / native capture source binding mismatch')
        image=self.rgb/f'{index:04d}.png';write_png(image,rgb)
        digest=hashlib.sha256(image.read_bytes()).hexdigest()
        frame=dict(schema='v1-public-frame/0.1',runId=self.run_id,streamId=self.run_id+'/rgb',frameIndex=index,
          imagePath=self.run_id+'/public/rgb/'+image.name,imageSha256=digest,width=int(rgb.shape[1]),height=int(rgb.shape[0]),capturedAtSimSeconds=meta['time'])
        request=dict(op='frame',shotEpoch=1,requestId=f'{self.run_id}-{index}',selectionId=self.run_id+'/person',
                     modelRunId=self.run_id+'/model',frame=frame)
        connection=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);connection.settimeout(35)
        try:
            connection.connect(os.environ.get('CAMERAMAN_MODEL_SOCKET','/work/model.sock'));connection.sendall((json.dumps(request)+'\n').encode())
            with connection.makefile('rb') as stream:raw=stream.readline(1024*1024)
            reply=json.loads(raw)
        finally:connection.close()
        if reply.get('op')!='frame':raise RuntimeError(reply)
        result=reply['result'];selection=reply['selection'];selection['initializationSource']='manual'
        public_frame={k:v for k,v in frame.items() if k!='imagePath'}
        public_frame.update(schema='v1-rgb-frame/0.1',colorSpace='sRGB',channelOrder='RGB',captureMode='offline-render-capture',sourceFPS=dict(numerator=15,denominator=1))
        depth=np.load(meta['depthPath'],allow_pickle=False)
        bbox=result.get('bboxPixels')
        measurement,evidence=(depth_measurement(depth,meta['K'],bbox,meta['cameraPose'],meta['time']) if bbox else (None,dict(valid=False,reason='no-public-tracked-box')))
        # Raw depth, K and image pose share the actual SDK capture. No person/world truth is read.
        payload=dict(frame=public_frame,result=result,selection=selection,measurement=measurement,cameraPose=meta['cameraPose'])
        return dict(payload=payload,index=index,time=meta['time'],image=image.name,sha256=digest,
          nativeCaptureIndex=meta['nativeCaptureIndex'],nativePhysicsStep=meta['nativePhysicsStep'],
          bbox=bbox,roi=evidence,selectionProvenance='Predeclared unique-highest-public-YOLO benchmark selection; manual enum only for existing core ABI, no human identity claim',
          RGBRawSHA=meta['rgbRawSHA'])
    def tick(self,t):
        self.clock=t
        if self.future is not None and self.future.done():
            try:
                row=self.future.result();self.vision_seq+=1
                self.messages.append(dict(channelId='vision',seq=self.vision_seq,sampledAtMs=int(math.floor(row['time']*1000+1e-7)),payload=row['payload']))
                self.results.write(json.dumps(row,allow_nan=False)+'\n');self.results.flush();self.vision_rows.append(row)
            except Exception as exc:
                self.model_errors.append(str(exc));self.stop_at=min(self.stop_at,t)
            self.future=None
            if self.pending is not None and t<self.stop_at:
                packet=self.pending;self.pending=None;self.start_model(packet)
        # Messages are actual ROS deliveries; application queues only add declared delivery delay.
        messages=self.messages;self.messages=[]
        for m in messages:self.messages_log.write(json.dumps(m,allow_nan=False)+'\n')
        reply=self.planner.request(dict(op='tick',time=t,messages=messages,stop=t>=self.stop_at or bool(self.model_errors)))
        self.last_view=reply;self.planner_rows.append(reply)
        reference=reply['reference']
        # A publication gap is not a revocation. Keep the last immutable reference
        # only within its ORIGINAL validity and only in the explicit waiting state.
        reference=effective_reference(reply,self.last_reference,t)
        self.last_reference=reference
        reply['effectiveReference']=reference
        self.core_log.write(json.dumps(reply,allow_nan=False)+'\n')
        signature=(reference['sessionId'],reference['sequence']) if reference else None
        if signature!=self.last_path_signature:
            self.publish_reference(reference,t);self.last_path_signature=signature
        return reply
    def publish_reference(self,reference,t):
        header=Header(frame_id='odom',stamp=stamp(reference['issuedAt'] if reference else t))
        path=Path(header=header)
        if reference and self.current_robot:
            od=self.current_robot['odometry'];camera=self.current_robot['self']['camera']
            target=reference['control']['position']
            camera_x,camera_y=camera['z'],-camera['x']
            gx=target['z']-(camera_x-od['x']);gy=-target['x']-(camera_y-od['y'])
            length=math.hypot(gx-od['x'],gy-od['y']);count=max(1,math.ceil(length/.08))
            if not math.isfinite(length) or length>20 or count>256:
                self.paths.publish(Path(header=header));return
            yaw=math.atan2(gy-od['y'],gx-od['x'])
            for i in range(count+1):
                pose=PoseStamped(header=header);pose.pose.position.x=od['x']+(gx-od['x'])*i/count;pose.pose.position.y=od['y']+(gy-od['y'])*i/count
                pose.pose.orientation.z=math.sin(yaw/2);pose.pose.orientation.w=math.cos(yaw/2);path.poses.append(pose)
            joints=self.current_robot['joints'];orient=reference['control']['orientation']
            angle=lambda x:math.atan2(math.sin(x),math.cos(x))
            gyaw=joints['gimbal_yaw_joint']-angle(orient['yaw']-camera['yaw'])
            gpitch=joints['gimbal_pitch_joint']+orient['pitch']-camera['pitch']
            self.gimbals.publish(Vector3(x=max(-.35,min(.35,gyaw)),y=max(-.12,min(.12,gpitch))))
            self.references_published+=1
        self.paths.publish(path)
    def close(self):
        self.publish_reference(None,self.clock)
        self.pool.shutdown(wait=True,cancel_futures=True)
        self.planner.close();self.results.close();self.core_log.close();self.messages_log.close()
        result=dict(processedImages=len(self.vision_rows),droppedBeforeInference=self.dropped_images,modelErrors=self.model_errors,
          referencePublications=self.references_published,sourceContext=self.source_context,
          scope='ROS simulated-sensor -> delayed current core -> reference path only; no direct motor commands or GT input')
        (self.out/'APPLICATION.json').write_text(json.dumps(result,indent=2))
        self.destroy_node()
