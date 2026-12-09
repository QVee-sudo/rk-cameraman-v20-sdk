// AP3 changes publication ownership only. All observation/estimation is frozen AP2-C0.
import {createPlanner as createC0} from '../optional-position-v2/index.mjs';
import {cameraReference,point} from '../geometry/geometry-da78cedc.mjs';
export const PLANNER_ID='optional-position-v3',PLANNER_VERSION='3.0.0';
const clone=structuredClone,finite=Number.isFinite,EPS=1e-12;
class Planner {
 constructor({scheme,auxiliaryEnabled=false,subjectBinding}={}){if(scheme!=='U0')throw new TypeError('Explicit AP3 scheme U0 required');this.core=createC0({candidate:'C0',auxiliaryEnabled,subjectBinding});this.epoch=0;this.clear();}
 clear(){this.epoch++;this.taskSession=null;this.sequence=0;this.sourceEpoch=0;this.lastSource='none';this.active=null;this.lastEmitted=null;this.lastPublishTime=null;this.ray=null;this.height=null;this.output=null;}
 reset(){this.core.reset();this.clear();}
 feedback(i){const f=i?.execution?.feedback,r=this.lastEmitted;if(!f||!r)return {association:'missing',status:'unknown'};const matched=f.sessionId===r.sessionId&&f.sequence===r.sequence&&f.issuedAt===r.issuedAt,revoked=!this.active&&f.sessionId===r.sessionId&&f.sequence===r.sequence&&f.issuedAt===null&&['braking','stopped'].includes(f.phase);if(!matched&&!revoked)return {association:'mismatched',status:'unknown'};if(!finite(f.timestamp)||!finite(i.time)||f.timestamp>i.time||f.timestamp<r.issuedAt||i.time-f.timestamp>.15+EPS)return {association:'stale-or-future',status:'unknown'};const proof=matched&&f.proof?.scope==='reference-prefix-and-brake'&&f.proof.sessionId===r.sessionId&&f.proof.sequence===r.sequence&&f.proof.issuedAt===r.issuedAt;return {association:revoked?'revoked':'matched',status:f.status==='verified'&&!proof?'unknown':(['verified','limited','blocked','unknown'].includes(f.status)?f.status:'unknown'),phase:f.phase,referenceSessionId:r.sessionId,sequence:r.sequence,proofAssociated:!!proof,timestamp:f.timestamp};}
 step(input){
  if(input?.task?.sessionId&&input.task.sessionId!==this.taskSession){this.clear();this.taskSession=input.task.sessionId;}
  const execution=this.feedback(input),out=this.core.step(input),core=this.core.inspect(),s=out.subjectState,l=s.location,image=s.image,t=input?.time,cap=input?.capabilities?.continuousReference,c=input?.self?.camera,source=s.policy.positionSource;
  let reason='position-unknown',eligible=true,created=false;
  const task=input?.task;
  if(!finite(t)||t<0||!finite(input?.dt)||Math.abs(input.dt-1/60)>EPS)reason='invalid-time-or-step',eligible=false;
  else if(task?.version!=='1.0'||typeof task.sessionId!=='string'||!task.sessionId.trim()||task.subjectId!=='primary'||task.presetId!=='continuous-follow-v1'||task.startTime!==0||typeof task.cancelled!=='boolean')reason='invalid-task',eligible=false;
  else if(core.fault||core.baseline.fault||core.baseline.cancelled||task.cancelled||t>=25)reason=core.fault??core.baseline.fault??(core.baseline.cancelled||task.cancelled?'task-cancelled':'follow-window-ended'),eligible=false;
  else if(s.association.status==='conflict')reason='subject-association-conflict',eligible=false;
  else if(!point(c)||!finite(c.yaw)||!finite(c.pitch)||!finite(input.self.speed)||input.self.speed<0||cap?.version!=='1.0'||!finite(cap.maxForecastSeconds)||cap.maxForecastSeconds<=0||!finite(cap.referenceTTL)||cap.referenceTTL<=0||input.capabilities.cameraHeight?.fixed!==undefined&&(!finite(input.capabilities.cameraHeight.fixed)||input.capabilities.cameraHeight.fixed<=0))reason='self-or-capability-unavailable',eligible=false;
  else if(!l.valid||!point(l.position)||!point(l.velocity)||!finite(l.capturedAt)||l.capturedAt<0||l.capturedAt>t||!finite(l.age)||l.age<0||l.age>.8)reason='position-unknown',eligible=false;
  else if(image.status!=='visible'||!finite(image.capturedAt)||image.capturedAt>t||!finite(image.age)||image.age<0||image.age>.2)reason='image-unknown-or-unavailable',eligible=false;
  const duration=eligible?Math.min(.5,cap.maxForecastSeconds,.8-l.age):null,ttl=eligible?Math.min(.15,cap.referenceTTL,duration,.8-l.age,image.capturedAt+.2-t):null;
  if(eligible&&(!finite(duration)||!finite(ttl)||duration<2*input.dt||ttl<2*input.dt)){reason='insufficient-source-image-or-reference-budget';eligible=false;}
  // Source changes revoke old authority; estimator histories and initial geometry survive.
  if(source!==this.lastSource){this.sourceEpoch++;this.active=null;this.lastSource=source;}
  if(this.active&&(t>=this.active.validUntil-EPS||this.active.forecast.duration>cap?.maxForecastSeconds||this.active.validUntil>this.active.issuedAt+cap?.referenceTTL+EPS))this.active=null;
  if(!eligible)this.active=null;
  else {
   if(!this.ray){const d=Math.hypot(c.x-l.position.x,c.z-l.position.z);this.ray=clone(core.ray??core.baseline.ray??(d>EPS?{x:(c.x-l.position.x)/d,z:(c.z-l.position.z)/d}:{x:-Math.sin(c.yaw),z:-Math.cos(c.yaw)}));this.height=core.height??core.baseline.height??input.capabilities.cameraHeight?.fixed??c.y;}
   if(this.lastPublishTime!==null&&t-this.lastPublishTime<.1-EPS)reason=this.active?'retained-immutable-reference':'awaiting-publication-tick';
   else {
    // No pending concrete reference: compute BOTH control and forecast at creation time.
    const at=offset=>cameraReference({x:l.position.x+l.velocity.x*offset,y:l.position.y,z:l.position.z+l.velocity.z*offset},this.ray,this.height,l.velocity),control=at(0);
    this.active={schema:'continuous-camera-reference/1.0',sessionId:`ap3/${task.sessionId}/epoch-${this.epoch}/source-${this.sourceEpoch}`,sequence:++this.sequence,issuedAt:t,validUntil:t+ttl,sourceTime:l.capturedAt,leadSeconds:0,control,forecast:{duration,samples:[{offset:0,...clone(control)},{offset:duration,...at(duration)}]}};
    this.lastPublishTime=t;created=true;reason='current-estimate-reference-published';
   }
  }
  const ref=this.active;if(ref)this.lastEmitted=clone(ref);
  out.reference=ref?clone(ref):null;out.state=ref?(l.kind==='predicted'?'预测':'跟踪'):'等待观察';
  Object.assign(out.subjectState.policy,{intent:ref?'translation':s.policy.facingSuggestion?'orientation-only':'revoke',translationAllowed:!!ref,reason});
  Object.assign(out.diagnostics,{reason,referenceActive:!!ref,execution,ap3:{version:PLANNER_VERSION,scheme:'U0',created,publicationClock:this.lastPublishTime,source,epoch:this.epoch,sourceEpoch:this.sourceEpoch,legacyReason:out.diagnostics.ap1.reason,legacyExecution:out.diagnostics.ap1.execution,currentInputEligible:eligible,forecastBudget:duration,referenceBudget:ttl,execution}});
  // Report feedback against the actual previous AP3 submission, never the core's hidden ID.
  out.diagnostics.ap1.execution=clone(execution);
  Object.assign(out.shotStatus,{referenceSessionId:ref?.sessionId??this.lastEmitted?.sessionId??null,reason});
  this.output=clone(out);return clone(out);
 }
 inspect(){const core=this.core.inspect();return clone({...core,version:PLANNER_VERSION,active:this.active,lastEmitted:this.lastEmitted,ray:this.ray,height:this.height,subjectState:this.output?.subjectState??null,ap3:{scheme:'U0',epoch:this.epoch,sequence:this.sequence,sourceEpoch:this.sourceEpoch,lastSource:this.lastSource,lastPublishTime:this.lastPublishTime,legacyActive:core.active}});}
}
export function createPlanner(config){return new Planner(config);}
