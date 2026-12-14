// ROS boundary around current core: no SDK, images, private geometry, or device writer.
import readline from 'node:readline';
import {createAssembly} from '../../../algorithms/pipeline/assembly/index.mjs';
import {CampInputGateway} from '../../mujoco/camp/input_gateway.mjs';

const rangingBackend=process.env.CAMERAMAN_RANGING_BACKEND??'native_depth';
const externalRange=['height_prior','learned_depth'].includes(rangingBackend);

// Pass through the identity shipped with this RGB result. Never repair missing
// or stale identity by substituting the selection retained by the planner.
function externalDelivery(v,time){
  const {selection:owner,result,measurement:m}=v;
  if(!owner||owner.streamId!==v.frame.streamId||v.frame.runId!==sessionId||
     m.source!=='external-result'||!Number.isFinite(m.deliveredAt)||
     m.deliveredAt<m.timestamp||m.deliveredAt>time)return null;
  const {runId,streamId,frameIndex,imageSha256,capturedAtSimSeconds,bboxPixels}=result;
  return {selectionId:owner.selectionId,logicalSubjectId:owner.logicalSubjectId,
    sourceFrame:{runId,streamId,frameIndex,imageSha256,capturedAtSimSeconds,bboxPixels},
    measurement:{...m,deliveredAt:time}};
}

let gateway=null,core=null,selection=null,lastVision=null,controlActive=false,latched=null;
let steps=0,references=0,sessionId=null;
const reset=(context,delays)=>{sessionId=context.sessionId;gateway=new CampInputGateway({...context,delays});core=null;selection=null;lastVision=null;controlActive=false;latched=null;steps=0;references=0;};
const rl=readline.createInterface({input:process.stdin,crlfDelay:Infinity});
for await(const line of rl){
  try{
    if(Buffer.byteLength(line)>65536)throw new Error('Oversize public input');
    const row=JSON.parse(line);
    if(row.op==='init'){reset(row.context,row.delays);console.log(JSON.stringify({ok:true}));continue;}
    if(!gateway)throw new Error('Initialization required');
    if(row.op==='close'){console.log(JSON.stringify({ok:true,steps,references,counts:gateway.counts}));break;}
    if(row.op!=='tick')throw new Error('Unknown operation');
    const t=row.time,now=Math.floor(t*1000+1e-7);
    if(!Number.isFinite(t)||t<0||t>30)throw new Error('Bounded simulation shot required');
    for(const m of row.messages??[])gateway.enqueue(m.channelId,m.seq,m.sampledAtMs,m.payload,now,m.extra);
    const snapshot=gateway.advance(now);steps++;
    const vision=snapshot.fields.vision;
    const robot=snapshot.fields.odometry;
    const imu=snapshot.fields.imu;
    let delivery=null,measurementDelivery=null;
    if(vision.valid&&vision.seq!==lastVision){
      lastVision=vision.seq;
      const v=vision.value;
      if(!core&&v.selection){
        selection=v.selection;
        core=createAssembly({sessionId,expectedClass:'person',clockMode:'lockstep-functional',enableSimMeasurement:rangingBackend==='native_depth',enableExternalMeasurement:externalRange});
        core.select(selection);
      }
      if(core){
        core.registerCapture(v.frame,{cameraPose:v.cameraPose,capturedAtClientSeconds:v.frame.capturedAtSimSeconds,clientClockDomain:'p26-simulation'});
        delivery={frame:v.frame,result:v.result};
        if(v.measurement)measurementDelivery=externalRange?externalDelivery(v,t):{selectionId:selection.selectionId,logicalSubjectId:selection.logicalSubjectId,
          measurement:{...v.measurement,deliveredAt:t}};
      }
    }
    if(row.stop===true){latched??='operator-stop';core?.stop(latched);}
    if(controlActive&&(!robot.valid||!imu.valid||!vision.valid)){
      latched??='critical-input-expired';core?.stop(latched);
    }
    let result=null;
    if(core&&robot.valid&&imu.valid){
      const self=robot.value.self;
      const capabilities={maxSpeed:Number(process.env.CAMERAMAN_SIM_MAX_SPEED??'.25'),maxAccel:.30,cameraHeight:{fixed:self.camera.y},camera:{verticalFov:65*Math.PI/180,aspect:4/3},
        continuousReference:{version:'1.0',maxForecastSeconds:.5,referenceTTL:.15}};
      result=core.step({time:t,dt:1/60,self,capabilities,execution:{feedback:row.executionFeedback??null},delivery,measurementDelivery,cancelled:row.stop===true});
    }
    const reference=latched?null:result?.reference??null;
    if(reference){controlActive=true;references++;}
    console.log(JSON.stringify({ok:true,time:t,reference,state:latched?'HOLD':result?.state??'WAIT_INPUT',
      reason:latched??result?.diagnostics.reason??'awaiting-sensors-or-selection',
      sourceAgeMs:Object.fromEntries(Object.entries(snapshot.fields).map(([id,f])=>[id,f.ageMs])),
      sourceValidity:Object.fromEntries(Object.entries(snapshot.fields).map(([id,f])=>[id,f.valid])),
      ...(externalRange?{worldSource:result?.diagnostics.worldSource??'none',measurementSource:result?.diagnostics.measurementSource??null}:{}),
      queueCounts:gateway.counts,coreCounters:result?.diagnostics.counters??null}));
  }catch(error){console.log(JSON.stringify({ok:false,error:String(error.message)}));process.exitCode=2;break;}
}
