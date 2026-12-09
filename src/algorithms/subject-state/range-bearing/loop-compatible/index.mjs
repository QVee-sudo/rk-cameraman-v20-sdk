import {createEstimate} from './estimate.mjs';
import {point,cameraReference} from '../../../shot-planning/follow/loop-compatible/geometry/geometry.mjs';
import {normalizeObservation} from '../../../shot-planning/follow/loop-compatible/geometry/observation.mjs';
export const PLANNER_ID='continuous-follow-v1';
export const PLANNER_VERSION='2.0.0';
export const CONSTANTS=Object.freeze({dt:1/60,publishSeconds:.1,predictionSeconds:.8,leadSeconds:.3,maxForecastSeconds:.5,referenceTTL:.15,shootStart:5,shootEnd:25,end:30});
const copy=x=>structuredClone(x),finite=Number.isFinite,EPS=1e-12;
const taskValid=t=>t?.version==='1.0'&&typeof t.sessionId==='string'&&t.sessionId.trim().length>0&&t.subjectId==='primary'&&t.presetId===PLANNER_ID&&t.startTime===0&&typeof t.cancelled==='boolean';
const taskKey=t=>JSON.stringify([t.version,t.sessionId,t.subjectId,t.presetId,t.startTime]);

class ContinuousPlanner {
 constructor(estimator,configuration){this.variant='V';this.method=estimator;this.configuration=configuration;this.epoch=0;this.reset();}
 reset(){
  this.epoch++;this.sequence=0;this.task=null;this.key=null;this.sessionId=null;this.lastTime=null;this.lastIssueTime=null;this.active=null;this.lastIssued=null;
  this.ray=null;this.height=null;this.mode=null;this.cancelled=false;this.fault=null;this.estimate=null;this.sourceTime=null;this.estimator=createEstimate(this.method,this.configuration);this.estimateUpdates=0;this.feedbackForStep=null;this.output=null;
 }
 feedback(input){
  const f=input.execution?.feedback,g=this.lastIssued,t=input.time;
  if(!f||!finite(t))return {association:'missing',status:'unknown',phase:null};
  const revoked=!!g&&!this.active&&f.sessionId===g.sessionId&&f.sequence===g.sequence&&f.issuedAt===null&&['braking','stopped'].includes(f.phase);
  if(!g||f.sessionId!==g.sessionId||f.sequence!==g.sequence||!revoked&&f.issuedAt!==g.issuedAt)return {association:'mismatched',status:'unknown',phase:null};
  if(!finite(f.timestamp)||f.timestamp>t||f.timestamp<g.issuedAt||t-f.timestamp>CONSTANTS.referenceTTL+EPS)return {association:'stale-or-future',status:'unknown',phase:null};
  const proofOK=!revoked&&f.proof?.scope==='reference-prefix-and-brake'&&f.proof.sessionId===g.sessionId&&f.proof.sequence===g.sequence;
  return {association:revoked?'revoked':'matched',sessionId:f.sessionId,sequence:f.sequence,timestamp:f.timestamp,phase:f.phase??null,status:f.status==='verified'&&!proofOK?'unknown':(['verified','limited','blocked','unknown'].includes(f.status)?f.status:'unknown'),proofScope:f.proof?.scope??null,proofAssociated:proofOK,
   errors:Object.fromEntries(['positionError','velocityError','yawError','pitchError'].map(k=>[k,finite(f[k])?f[k]:null])),reasons:Array.isArray(f.reasons)?copy(f.reasons):[]};
 }
 emit(input,reference,reason,extra={}){
  const t=finite(input?.time)?input.time:null,age=t!==null&&this.task?t-this.task.startTime:null,feedback=this.feedbackForStep??this.feedback(input??{}),speed=input?.self?.speed;
  let phase=age===null?'waiting':age<CONSTANTS.shootStart?'preparing':age<CONSTANTS.shootEnd?'shooting':speed===0?(age>=CONSTANTS.end?'completed':'stopped'):'braking';
  if(this.cancelled)phase='cancelled';if(this.fault)phase='error';
  const diagnostics={estimator:this.method,estimation:this.estimate?copy(this.estimate):null,variant:this.variant,reason,epoch:this.epoch,sourceTime:this.sourceTime,sourceAge:this.sourceTime!==null&&t!==null?t-this.sourceTime:null,estimateState:this.estimate?.state??'等待观察',estimateUpdates:this.estimateUpdates,referenceActive:!!reference,execution:feedback,...extra};
  this.output={reference:reference?copy(reference):null,state:reference?(this.estimate?.state??'等待观察'):'等待观察',diagnostics,shotStatus:{sessionId:this.task?.sessionId??null,referenceSessionId:this.sessionId,phase,time:t,elapsedSeconds:age,reason,qualityEvaluated:false}};return copy(this.output);
 }
 stop(input,reason,extra={}){this.active=null;return this.emit(input,null,reason,extra);}
 step(input){
  this.feedbackForStep=null;
  if(!input||!finite(input.time)||input.time<0||!finite(input.dt)||Math.abs(input.dt-CONSTANTS.dt)>EPS)return this.stop(input??{},'invalid-time-or-step');
  const raw=input.task;
  if(!taskValid(raw))return this.stop(input,'invalid-or-missing-task');
  if(!this.task||raw.sessionId!==this.task.sessionId){this.reset();this.task=Object.fromEntries(['version','sessionId','subjectId','presetId','startTime','cancelled'].map(k=>[k,raw[k]]));this.key=taskKey(raw);this.sessionId=`ct2-${this.method}/${raw.sessionId}/${this.variant}/epoch-${this.epoch}`;}
  this.feedbackForStep=this.feedback(input); // Always belongs to the PREVIOUS emitted reference.
  if(taskKey(raw)!==this.key){this.fault='task-changed-without-new-session';return this.stop(input,this.fault);}
  if(this.lastTime!==null&&input.time<this.lastTime){this.fault='time-rewind-requires-reset';return this.stop(input,this.fault);}
  this.cancelled||=raw.cancelled;
  if(this.fault)return this.stop(input,this.fault);
  const c=input.self?.camera,cap=input.capabilities?.continuousReference;
  if(!point(c)||!finite(c.yaw)||!finite(c.pitch)||!finite(input.self.speed)||input.self.speed<0)return this.stop(input,'invalid-self-state');
  if(cap?.version!=='1.0'||!finite(cap.maxForecastSeconds)||cap.maxForecastSeconds<=0||!finite(cap.referenceTTL)||cap.referenceTTL<=0)return this.stop(input,'continuous-interface-unavailable');
  const t=input.time,duplicate=t===this.lastTime;
  if(!duplicate){
   const o=normalizeObservation(input.observation,input.capabilities.camera,this.task.subjectId,this.mode);
   if(o.associationError||o.mode&&this.mode&&o.mode!==this.mode){this.estimator.reset();this.active=null;}
   if(o.mode)this.mode=o.mode;
   this.estimate=this.estimator.update({time:t,observation:o.observation});this.estimateUpdates++;this.lastTime=t;
   this.sourceTime=finite(this.estimate.positionTimestamp)?this.estimate.positionTimestamp:finite(this.estimate.age)?t-this.estimate.age:null;
   if(o.associationError)return this.stop(input,'subject-association-mismatch');
  }
  if(this.cancelled)return this.stop(input,'task-cancelled');
  if(input.time-this.task.startTime>=CONSTANTS.shootEnd)return this.stop(input,'follow-window-ended');
  const e=this.estimate,sourceTime=this.sourceTime;
  if(!point(e?.position)||!finite(sourceTime)||sourceTime<0||sourceTime>t)return this.stop(input,'position-unknown');
  const lead=this.variant==='L'?CONSTANTS.leadSeconds:0,age=t-sourceTime;
  const duration=Math.min(CONSTANTS.maxForecastSeconds,cap.maxForecastSeconds,CONSTANTS.predictionSeconds-age-lead);
  if(duration<2*input.dt)return this.stop(input,'insufficient-extrapolation-budget',{leadSeconds:lead,remainingForecast:duration});
  if(cap.referenceTTL<2*input.dt)return this.stop(input,'insufficient-reference-ttl');
  if(!this.ray){
   const d=Math.hypot(c.x-e.position.x,c.z-e.position.z);this.ray=d>EPS?{x:(c.x-e.position.x)/d,z:(c.z-e.position.z)/d}:{x:-Math.sin(c.yaw),z:-Math.cos(c.yaw)};
   this.height=finite(input.capabilities.cameraHeight?.fixed)?input.capabilities.cameraHeight.fixed:c.y;
  }
  if(this.active&&(t>=this.active.validUntil-EPS||this.active.forecast.duration>cap.maxForecastSeconds||this.active.validUntil>this.active.issuedAt+cap.referenceTTL+EPS))this.active=null;
  if(this.lastIssueTime!==null&&t-this.lastIssueTime<CONSTANTS.publishSeconds-EPS)return this.emit(input,this.active,this.active?'retained-immutable-reference':'awaiting-publication-tick',{leadSeconds:lead});
  const velocity=this.variant==='P'?{x:0,y:0,z:0}:{x:e.velocity.x,y:0,z:e.velocity.z};
  if(!point(velocity))return this.stop(input,'invalid-estimated-velocity');
  const at=offset=>{
   const p={x:e.position.x+(lead+offset)*velocity.x,y:e.position.y,z:e.position.z+(lead+offset)*velocity.z};
   return cameraReference(p,this.ray,this.height,velocity);
  };
  const control=at(0),reference={schema:'continuous-camera-reference/1.0',sessionId:this.sessionId,sequence:++this.sequence,issuedAt:t,validUntil:Math.min(t+CONSTANTS.referenceTTL,t+cap.referenceTTL,t+duration,sourceTime+CONSTANTS.predictionSeconds),sourceTime,leadSeconds:lead,control,forecast:{duration,samples:[{offset:0,...copy(control)},{offset:duration,...at(duration)}]}};
  this.lastIssueTime=t;this.active=copy(reference);this.lastIssued=copy(reference);
  return this.emit(input,reference,'reference-published',{leadSeconds:lead,forecastDuration:duration});
 }
 inspect(){return copy({variant:this.variant,epoch:this.epoch,sequence:this.sequence,sessionId:this.sessionId,lastTime:this.lastTime,lastIssueTime:this.lastIssueTime,ray:this.ray,height:this.height,estimate:this.estimate,estimateUpdates:this.estimateUpdates,cancelled:this.cancelled,fault:this.fault,active:this.active});}
}
export function createPlanner({estimator}={}){if(!['ema','cv-kf'].includes(estimator))throw new TypeError('estimator must be ema or cv-kf');return new ContinuousPlanner(estimator);}
export function createDevelopmentPlanner({estimator='cv-kf',configuration}={}){return new ContinuousPlanner(estimator,configuration);}
