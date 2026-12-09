import {createPlanner as createBaseline} from '../../../../subject-state/range-bearing/loop-compatible/index.mjs';
import {cameraReference,point} from '../geometry/geometry.mjs';
import {AuxiliaryEstimate,bindingConfig} from './auxiliary.mjs';
import {ImageState} from './image.mjs';
export const PLANNER_ID='optional-position-v1',PLANNER_VERSION='1.0.0';
const clone=structuredClone,finite=Number.isFinite,EPS=1e-12;
const allowed=i=>Object.fromEntries(['time','dt','task','self','capabilities','execution','observation'].map(k=>[k,i?.[k]]));
class Planner{
 constructor({auxiliaryEnabled=false,subjectBinding}={}){if(typeof auxiliaryEnabled!=='boolean')throw new TypeError('auxiliaryEnabled must be boolean');this.enabled=auxiliaryEnabled;this.binding=auxiliaryEnabled?bindingConfig(subjectBinding):null;this.base=createBaseline({estimator:'cv-kf'});this.aux=new AuxiliaryEstimate(this.binding);this.image=new ImageState();this.epoch=0;this.clear();}
 clear(){this.epoch++;this.aux.reset();this.image.reset();this.taskSession=null;this.lastTime=null;this.lastSource='none';this.routeEpoch=0;this.recoveryGeneration=0;this.sequence=0;this.ray=null;this.height=null;this.active=null;this.lastEmitted=null;this.lastIssue=null;this.lastPublishTime=null;this.interrupted=false;this.auxUsed=false;this.output=null;this.cancelled=false;this.fault=null;}
 reset(){this.base.reset();this.clear();}
 execution(input){const f=input.execution?.feedback,r=this.lastEmitted;if(!f||!r)return {association:'missing',status:'unknown'};const match=f.sessionId===r.sessionId&&f.sequence===r.sequence&&f.issuedAt===r.issuedAt,revoked=!this.active&&f.sessionId===r.sessionId&&f.sequence===r.sequence&&f.issuedAt===null&&['braking','stopped'].includes(f.phase);if(!match&&!revoked)return{association:'mismatched',status:'unknown'};if(!finite(f.timestamp)||f.timestamp>input.time||f.timestamp<r.issuedAt||input.time-f.timestamp>.15+EPS)return{association:'stale-or-future',status:'unknown'};const proof=match&&f.proof?.scope==='reference-prefix-and-brake'&&f.proof.sessionId===r.sessionId&&f.proof.sequence===r.sequence&&f.proof.issuedAt===r.issuedAt;return{association:revoked?'revoked':'matched',status:f.status==='verified'&&!proof?'unknown':f.status,phase:f.phase,referenceSessionId:r.sessionId,sequence:r.sequence,proofAssociated:!!proof,timestamp:f.timestamp};}
 step(input){
  const validTime=finite(input?.time)&&input.time>=0&&finite(input.dt)&&Math.abs(input.dt-1/60)<=EPS,t=input?.time;
  if(validTime&&input.task?.sessionId&&input.task.sessionId!==this.taskSession){if(this.taskSession!==null)this.clear();this.taskSession=input.task.sessionId;}
  const feedback=this.execution(input??{}),original=this.base.step(clone(allowed(input))),base=this.base.inspect();
  if(!validTime)return this.finish(original,null,'none',null,null,'invalid-time-or-step',feedback,input);
  if(this.lastTime!==null&&t<this.lastTime)this.fault='time-rewind-requires-reset';this.lastTime=t;this.cancelled||=input.task?.cancelled===true;
  const image=this.image.update(input.observation,t,input.task?.subjectId),auxiliary=this.enabled?this.aux.update(input.auxiliaryPosition,t,input.task):this.aux.query(t),e=base.estimate,originalPosition=point(e?.position)&&finite(e?.positionTimestamp)&&t-e.positionTimestamp<=.8;
  const location=originalPosition?{valid:true,position:clone(e.position),velocity:clone(e.velocity),capturedAt:e.positionTimestamp,age:t-e.positionTimestamp,sourceId:'original-observation',kind:t===e.positionTimestamp?'measured':'predicted',uncertainty:{available:finite(e.measurement?.rangeStdDevM),stdM:finite(e.measurement?.rangeStdDevM)?e.measurement.rangeStdDevM:null}}:auxiliary;
  let source=originalPosition?'original':auxiliary.valid?'auxiliary':'none',reference=null,reason='position-unknown';
  const validTask=input.task?.version==='1.0'&&input.task?.subjectId==='primary'&&input.task?.presetId==='continuous-follow-v1'&&input.task?.startTime===0&&typeof input.task?.cancelled==='boolean';
  if(!validTask||this.fault||base.fault||this.cancelled||t>=25){reason=this.cancelled?'task-cancelled':t>=25?'follow-window-ended':this.fault??base.fault??'invalid-task';}
  else if(image.status!=='visible'){reason=image.status==='not-visible'?'image-not-visible':'image-unknown-or-expired';}
  else if(source==='original'){
   reference=original.reference?clone(original.reference):null;reason=reference?'original-position-priority':original.diagnostics.reason;
   if(reference&&(this.auxUsed||this.interrupted)){if(this.lastSource!=='original')this.routeEpoch++;reference.sessionId=`ap1/${input.task.sessionId}/epoch-${this.epoch}/original-${this.routeEpoch}/resume-${this.recoveryGeneration}`;}
  }else if(source==='auxiliary'){
   if(!point(input.self?.camera)||!finite(input.self.camera.yaw)||!finite(input.self.camera.pitch)||!finite(input.self.speed)||input.self.speed<0||input.capabilities?.continuousReference?.version!=='1.0'||!finite(input.capabilities.continuousReference.maxForecastSeconds)||input.capabilities.continuousReference.maxForecastSeconds<=0||!finite(input.capabilities.continuousReference.referenceTTL)||input.capabilities.continuousReference.referenceTTL<=0||input.capabilities.cameraHeight?.fixed!==undefined&&(!finite(input.capabilities.cameraHeight.fixed)||input.capabilities.cameraHeight.fixed<=0)){reason='self-or-capability-unavailable';}
   else{
    if(this.lastSource!=='auxiliary'){this.routeEpoch++;this.active=null;this.auxUsed=true;}
    if(!this.ray){const c=input.self.camera,d=Math.hypot(c.x-location.position.x,c.z-location.position.z);this.ray=base.ray??(d>EPS?{x:(c.x-location.position.x)/d,z:(c.z-location.position.z)/d}:{x:-Math.sin(c.yaw),z:-Math.cos(c.yaw)});this.height=base.height??input.capabilities.cameraHeight?.fixed??c.y;}
    const cap=input.capabilities.continuousReference,duration=Math.min(.5,cap.maxForecastSeconds,.8-location.age),ttl=Math.min(.15,cap.referenceTTL,duration,image.capturedAt+.2-t,.8-location.age);
    if(!finite(duration)||!finite(ttl)||duration<2*input.dt||ttl<2*input.dt){reason='insufficient-source-image-or-reference-budget';}
    else if(this.active&&this.active.sessionId.includes('/auxiliary-')&&t<this.active.validUntil-EPS&&this.lastIssue!==null&&t-this.lastIssue<.1-EPS){reference=clone(this.active);reason='retained-immutable-auxiliary-reference';}
    else if(this.lastIssue!==null&&t-this.lastIssue<.1-EPS){reason='awaiting-publication-tick';}
    else{const at=offset=>cameraReference({x:location.position.x+location.velocity.x*offset,y:location.position.y,z:location.position.z+location.velocity.z*offset},this.ray,this.height,location.velocity),control=at(0);reference={schema:'continuous-camera-reference/1.0',sessionId:`ap1/${input.task.sessionId}/epoch-${this.epoch}/auxiliary-${this.routeEpoch}`,sequence:++this.sequence,issuedAt:t,validUntil:t+ttl,sourceTime:location.capturedAt,leadSeconds:0,control,forecast:{duration,samples:[{offset:0,...clone(control)},{offset:duration,...at(duration)}]}};reason='visible-with-bound-auxiliary';}
   }
  }
  if(reference&&source==='original'&&this.lastSource==='auxiliary'&&this.lastIssue!==null&&t-this.lastIssue<.1-EPS){reference=null;reason='awaiting-source-switch-publication';}
  if(reference&&(!this.lastEmitted||reference.sessionId!==this.lastEmitted.sessionId||reference.sequence!==this.lastEmitted.sequence)&&this.lastPublishTime!==null&&t-this.lastPublishTime<.1-EPS){reference=null;reason='awaiting-publication-tick';}
  if(reference){if(!this.lastEmitted||reference.sessionId!==this.lastEmitted.sessionId||reference.sequence!==this.lastEmitted.sequence){this.lastIssue=reference.issuedAt;this.lastPublishTime=t;}this.active=clone(reference);this.lastEmitted=clone(reference);if(!this.ray&&base.ray){this.ray=clone(base.ray);this.height=base.height;}}
  else{if(this.active){this.interrupted=true;this.recoveryGeneration++;}this.active=null;}
  this.lastSource=source;return this.finish(original,reference,source,location,image,reason,feedback,input,auxiliary);
 }
 finish(original,reference,source,location,image,reason,execution,input,auxiliary){
  const c=input?.self?.camera,available=location?.valid&&point(c),facing=available?{yaw:Math.atan2(location.position.x-c.x,location.position.z-c.z),pitch:Math.atan2(location.position.y-c.y,Math.hypot(location.position.x-c.x,location.position.z-c.z))}:this.base.inspect().estimate?.bearing??null;
  const conflict=this.aux.conflict||image?.associationConflict,association={status:conflict?'conflict':this.aux.sample?'bound':'unconfirmed',deviceBinding:this.aux.conflict?'conflict':this.aux.sample?'bound':'unconfirmed',visualIdentity:'unconfirmed',basis:this.aux.sample?'explicit-session-mapping':'no-confirmed-device-sample',bindingId:this.binding?.bindingId??null};
  const subjectState={location:location?clone(location):{valid:false,position:null,velocity:{x:0,y:0,z:0},capturedAt:null,age:null,sourceId:null,kind:'unknown',uncertainty:{available:false,stdM:null}},image:image??{status:'unknown',bbox:null,capturedAt:null,age:null},association,policy:{positionSource:source,intent:reference?'translation':facing?'orientation-only':'revoke',translationAllowed:!!reference,reason,evidence:{positionCapturedAt:location?.capturedAt??null,imageCapturedAt:image?.capturedAt??null},facingSuggestion:facing?clone(facing):null,orientationExecution:'No orientation-only continuous interface; suggestion only, reference remains null.'}};
  this.output={...clone(original),reference:reference?clone(reference):null,state:reference?source==='original'?original.state:location?.kind==='predicted'?'预测':'跟踪':'等待观察',diagnostics:{...clone(original.diagnostics),reason,referenceActive:!!reference,ap1:{reason,source,epoch:this.epoch,routeEpoch:this.routeEpoch,baselineReason:original.diagnostics?.reason,auxiliaryEnabled:this.enabled,auxiliary:auxiliary?clone(auxiliary.channel):null,execution,sourceSwitchNoPriorAuthorization:true}},shotStatus:{...clone(original.shotStatus),referenceSessionId:reference?.sessionId??this.lastEmitted?.sessionId??null,reason,ap1:{imageUsability:image?.status==='visible'?'available':image?.status==='not-visible'?'unavailable':'unknown',creditGranted:false,qualityEvaluated:false}},subjectState};return clone(this.output);
 }
 inspect(){return clone({version:PLANNER_VERSION,epoch:this.epoch,routeEpoch:this.routeEpoch,sequence:this.sequence,lastSource:this.lastSource,lastTime:this.lastTime,active:this.active,lastEmitted:this.lastEmitted,ray:this.ray,height:this.height,auxiliary:this.aux.inspect(),baseline:this.base.inspect(),subjectState:this.output?.subjectState??null});}
}
export function createPlanner(config){return new Planner(config);}
