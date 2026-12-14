import {createPlanner as createU0} from '../../shot-planning/follow/loop-compatible/optional-position-v3/index.mjs';
import {finite,id,pose,copyPose,validBox,publicFrame,frameKey,bindResult,copyMeasurement} from './protocol.mjs';import {selectedBox} from './selection.mjs';
export const ASSEMBLY_ID='v1-assembly',ASSEMBLY_VERSION='0.1.0';
const clone=structuredClone,IMAGE_TTL=.2;
function matchesTrackedCapture(source,result,image,selection,m){
 if(!source||!image||result?.state!=='tracked'||result.selectionId!==selection.selectionId||
    result.logicalSubjectId!==selection.logicalSubjectId)return false;
 const {frame,cameraPose}=image;
 return frameKey(source)===frameKey(frame)&&source.capturedAtSimSeconds===frame.capturedAtSimSeconds&&
   m.timestamp===frame.capturedAtSimSeconds&&m.deliveredAt>=m.timestamp&&
   validBox(source.bboxPixels)&&source.bboxPixels.every((v,i)=>v===result.bboxPixels[i])&&
   !!cameraPose&&!!m.cameraPose&&['x','y','z','yaw','pitch'].every(k=>cameraPose[k]===m.cameraPose[k]);
}
function worldSource(config){
 if(config.enableExternalMeasurement)return config.enableSimMeasurement?'explicit-sim-and-external-measurements':'explicit-external-measurement-only';
 return config.enableSimMeasurement?'explicit-sim-measurement-only':'none';
}
class Assembly {
 constructor({sessionId,expectedClass,clockMode='offline-source-replay',clientClockDomain=null,enableSimMeasurement=false,enableExternalMeasurement=false,allowBenchmarkInitialization=false}={}){
  if(!id(sessionId)||!['dog','person'].includes(expectedClass)||!['offline-source-replay','live-client','lockstep-functional'].includes(clockMode)||clockMode==='live-client'&&!id(clientClockDomain)||typeof enableSimMeasurement!=='boolean'||typeof enableExternalMeasurement!=='boolean')throw TypeError('Explicit session/class/clock configuration required');
  this.config={sessionId,expectedClass,clockMode,clientClockDomain,enableSimMeasurement,enableExternalMeasurement,allowBenchmarkInitialization};this.epoch=0;this.usedSelections=new Set();this.reset();
 }
 reset(){this.epoch++;this.selection=null;this.planner=null;this.captureRegistry=new Map();this.seen=new Map();this.lastFrame=null;this.lastImage=null;this.lastTime=null;this.lastClientTime=null;this.lastMeasurementTime=null;this.lastMeasurementSignature=null;this.latchedReason=null;this.reason='manual-selection-required';this.state='WAIT_SELECTION';this.ingestion=null;this.output=null;this.cancelled=false;this.counters={newResults:0,duplicates:0,lateResults:0,rejectedResults:0,newMeasurements:0,duplicateMeasurements:0};}
 select(value){if(!id(value?.selectionId)||this.usedSelections.has(value.selectionId)||!id(value.logicalSubjectId)||!id(value.streamId)||!Number.isInteger(value.frameIndex)||value.frameIndex<0||!validBox(value.initBoxPixels)||!['manual',...(this.config.allowBenchmarkInitialization?['first-frame-GT-allowed']:[])].includes(value.initializationSource))throw TypeError('Fresh explicit manual selection required');if(this.usedSelections.size>=1024)throw Error('New external run required after1024 selections');this.usedSelections.add(value.selectionId);this.selection=Object.fromEntries(['selectionId','logicalSubjectId','streamId','frameIndex','initializationSource'].map(k=>[k,value[k]]));this.selection.initBoxPixels=[...value.initBoxPixels];this.epoch++;this.planner=createU0({scheme:'U0',auxiliaryEnabled:false});this.planner.reset();this.seen.clear();this.lastImage=this.lastFrame=null;this.lastTime=null;this.lastMeasurementTime=this.lastMeasurementSignature=null;this.latchedReason=null;this.cancelled=false;this.state='WAIT_VALID_RESULT';this.reason='awaiting-public-model-result';return {selectionId:value.selectionId,assemblyEpoch:this.epoch,plannerSessionId:`${this.config.sessionId}/selection-${this.epoch}`,identityConfirmed:false};}
 registerCapture(frame,metadata={}){const f=publicFrame(frame);if(this.config.clockMode==='live-client'&&(metadata.clientClockDomain!==this.config.clientClockDomain||!finite(metadata.capturedAtClientSeconds)||metadata.capturedAtClientSeconds<0))throw Error('capture-client-clock-unavailable');const value={frame:f,cameraPose:copyPose(metadata.cameraPose),capturedAtClientSeconds:metadata.capturedAtClientSeconds??null,clientClockDomain:metadata.clientClockDomain??null};const key=frameKey(f);if(this.captureRegistry.has(key)&&JSON.stringify(this.captureRegistry.get(key))!==JSON.stringify(value))throw Error('capture-id-mutated');this.captureRegistry.set(key,value);if(this.captureRegistry.size>256)this.captureRegistry.delete(this.captureRegistry.keys().next().value);return key;}
 stop(reason){this.latchedReason=reason;this.state='STOP_AWAIT_RESELECT';this.reason=reason;this.lastImage=null;}
 ingest(delivery,time,clientNow){if(!delivery)return false;const f=publicFrame(delivery.frame),r=delivery.result,binding=bindResult(f,r);if(f.streamId!==this.selection.streamId){this.counters.lateResults++;this.ingestion='other-stream-ignored';return false;}if(Object.hasOwn(r,'state')&&r.selectionId!==this.selection.selectionId){this.counters.lateResults++;this.ingestion='old-selection-ignored';return false;}const slot=`${binding.modelRunId}/${f.streamId}/${f.frameIndex}`,picked=selectedBox(f,r,this.selection,this.config.expectedClass),sig=JSON.stringify({frame:f,binding,selectionId:r.selectionId??null,state:r.state??null,picked});
  if(this.seen.has(slot)){if(this.seen.get(slot)!==sig){this.counters.rejectedResults++;this.stop('result-id-mutated');this.ingestion='mutated';}else{this.counters.duplicates++;this.ingestion='duplicate-no-refresh';}return false;}
  this.seen.set(slot,sig);if(this.seen.size>512)this.seen.delete(this.seen.keys().next().value);
  if(this.lastFrame&&(f.frameIndex<=this.lastFrame.frameIndex||f.capturedAtSimSeconds<=this.lastFrame.capturedAtSimSeconds)){this.counters.lateResults++;this.ingestion='out-of-order-ignored';return false;}
  const capture=this.captureRegistry.get(frameKey(f));if(this.config.clockMode==='live-client'){if(!capture||capture.clientClockDomain!==this.config.clientClockDomain||!finite(clientNow)||!finite(delivery.receivedAtClientSeconds)||delivery.clientClockDomain!==this.config.clientClockDomain||delivery.receivedAtClientSeconds<capture.capturedAtClientSeconds||delivery.receivedAtClientSeconds>clientNow||clientNow-capture.capturedAtClientSeconds>IMAGE_TTL){this.stop('client-source-age-or-clock-invalid');return false;}if(Math.abs((clientNow-capture.capturedAtClientSeconds)-(time-f.capturedAtSimSeconds))>1/60+1e-12){this.stop('client-simulation-time-not-aligned');return false;}}
  if(f.capturedAtSimSeconds>time||time-f.capturedAtSimSeconds>IMAGE_TTL){this.stop('source-image-expired-or-future');return false;}
  this.lastFrame=f;this.counters.newResults++;this.ingestion='new-public-result';if(picked.stop){this.stop(picked.stop);return false;}if(picked.ignore){this.ingestion=picked.ignore;return false;}if(picked.waiting){if(this.lastImage)this.stop(picked.waiting);else this.reason=picked.waiting;return false;}
  this.lastImage={frame:f,bbox:picked.bbox,cameraPose:capture?.cameraPose??null,capturedAtClientSeconds:capture?.capturedAtClientSeconds??null,associationBasis:picked.associationBasis,continuousAssociation:picked.continuousAssociation!==false};this.reason='public-selected-box-available';return true;
 }
 measurement(delivery,time,acceptedResult=null){
  if(!(this.config.enableSimMeasurement||this.config.enableExternalMeasurement)||!delivery)return null;
  if(delivery.selectionId!==this.selection.selectionId||delivery.logicalSubjectId!==this.selection.logicalSubjectId){this.reason='measurement-selection-mismatch';return null;}
  const m=copyMeasurement(delivery.measurement);
  const sim=this.config.enableSimMeasurement&&['sim-oracle','sim-sensor'].includes(m?.source);
  const external=this.config.enableExternalMeasurement&&m?.source==='external-result';
  if(!(sim||external)||m.targetId!=='primary'){this.reason=this.config.enableExternalMeasurement?'measurement-source-unavailable':'explicit-sim-measurement-unavailable';return null;}
  if(!finite(m.timestamp)||!finite(m.deliveredAt)||m.timestamp>time||m.deliveredAt>time){this.reason='measurement-clock-invalid';return null;}
  // Simulator measurements retain their independent delivery protocol. A range
  // derived from a tracked box is valid only with that newly accepted result.
  if(external&&!matchesTrackedCapture(delivery.sourceFrame,acceptedResult,this.lastImage,this.selection,m)){
   this.reason='external-measurement-binding-mismatch';return null;
  }
  const sig=JSON.stringify(m);
  if(this.lastMeasurementTime!==null&&m.timestamp<=this.lastMeasurementTime){
   this.counters.duplicateMeasurements++;
   if(m.timestamp===this.lastMeasurementTime&&sig!==this.lastMeasurementSignature)this.stop('measurement-id-mutated');
   return null;
  }
  this.lastMeasurementTime=m.timestamp;this.lastMeasurementSignature=sig;this.counters.newMeasurements++;return m;
 }
 step(input){const time=input?.time,dt=input?.dt,clientNow=input?.queryClientSeconds;if(!finite(time)||time<0||!finite(dt)||Math.abs(dt-1/60)>1e-12){this.stop('invalid-control-time-or-step');return this.finish(null,null,time);}
  if(this.lastTime!==null&&time<this.lastTime)this.stop('control-time-rewind');if(this.config.clockMode==='live-client'){if(!finite(clientNow)||clientNow<0||input.clientClockDomain!==this.config.clientClockDomain)this.stop('query-client-clock-unavailable');else if(this.lastClientTime!==null&&clientNow<this.lastClientTime)this.stop('query-client-time-rewind');if(finite(clientNow))this.lastClientTime=clientNow;}
  const duplicate=time===this.lastTime;this.lastTime=time;this.ingestion=null;
  if(!this.selection)return this.finish(null,null,time);
  if(input.cancelled===true){this.cancelled=true;this.stop('operator-cancelled');}
  if(input.subjectAssociation?.selectionId===this.selection.selectionId&&input.subjectAssociation.ambiguous===true)this.stop('explicit-subject-association-ambiguous');
  let isNew=false,m=null;
  if(!this.latchedReason&&!duplicate){try{isNew=this.ingest(input.delivery,time,clientNow);m=this.measurement(input.measurementDelivery,time,isNew?input.delivery.result:null);}catch(e){this.counters.rejectedResults++;this.stop(String(e.message??e));}}
  if(this.lastImage&&(time-this.lastImage.frame.capturedAtSimSeconds>IMAGE_TTL||this.config.clockMode==='live-client'&&clientNow-this.lastImage.capturedAtClientSeconds>IMAGE_TTL))this.stop('selected-image-expired');
  if(this.lastImage&&this.config.clockMode==='live-client'&&Math.abs((clientNow-this.lastImage.capturedAtClientSeconds)-(time-this.lastImage.frame.capturedAtSimSeconds))>dt+1e-12)this.stop('client-simulation-time-not-aligned');
  const image=this.latchedReason?null:this.lastImage,stamp=image?.frame.capturedAtSimSeconds??time;
  const observation={source:'v1-rgb-model',timestamp:stamp,targetId:'primary',valid:!!image,bbox:image?clone(image.bbox):null,camera:image?.cameraPose?clone(image.cameraPose):null,targetMeasurement:this.latchedReason?null:m};
  const task={version:'1.0',sessionId:`${this.config.sessionId}/selection-${this.epoch}`,subjectId:'primary',presetId:'continuous-follow-v1',startTime:0,cancelled:this.cancelled};
  const out=this.planner.step({time,dt,task,self:input.self,capabilities:input.capabilities,execution:input.execution??{feedback:null},observation});
  if(this.latchedReason){if(out.reference!==null)throw Error('Frozen U0 did not revoke invalid image');this.state='STOP_AWAIT_RESELECT';this.reason=this.latchedReason;}
  else if(!image){this.state='WAIT_VALID_RESULT';}
  else if(out.diagnostics.reason==='follow-window-ended'){this.state='SHOT_WINDOW_ENDED';this.reason='U0-has-fixed-25s-reference-window-new-shot-bridge-required';}
  else if(out.diagnostics.reason==='self-or-capability-unavailable'){this.state='WAIT_SELF_OR_CAPABILITY';this.reason=out.diagnostics.reason;}
  else if(!out.subjectState.location.valid){this.state='WAIT_WORLD';this.reason='visual-box-does-not-provide-world-distance';}
  else {this.state=out.reference?'FOLLOW_REFERENCE':'WAIT_U0_PUBLICATION';this.reason=out.subjectState.location.kind==='predicted'?'bounded-world-prediction':out.diagnostics.reason;}
  return this.finish(out,observation,time);
 }
 finish(planner,observation,time){this.output={schema:'v1-assembly-output/0.1',id:ASSEMBLY_ID,version:ASSEMBLY_VERSION,state:this.state,reference:planner?.reference?clone(planner.reference):null,observation:observation?clone(observation):null,planner:planner?clone(planner):null,diagnostics:{reason:this.reason,latchedStopReason:this.latchedReason,manualReselectionRequired:this.state==='STOP_AWAIT_RESELECT'||this.state==='WAIT_SELECTION',selection:this.selection?clone(this.selection):null,identityConfirmed:false,associationBasis:this.lastImage?.associationBasis??'no-current-public-association',logicalToU0Subject:'Selected logicalSubjectId maps to internal primary only; no physical identity claim',clockMode:this.config.clockMode,clientClockDomain:this.config.clientClockDomain,querySimSeconds:finite(time)?time:null,imageCapturedAtSimSeconds:this.lastImage?.frame.capturedAtSimSeconds??null,ingestion:this.ingestion,counters:clone(this.counters),sourceState:this.config.clockMode==='live-client'?'CLIENT_CLOCK_PROTOCOL_ONLY_NOT_CLOSED_LOOP':'OFFLINE_OR_LOCKSTEP_FUNCTIONAL_NOT_REALTIME',worldSource:worldSource(this.config),...(this.config.enableExternalMeasurement?{measurementSource:observation?.targetMeasurement?.source??null}:{}),orientationOnlyExecution:'U0 has suggestion only when no complete world location',closedLoopEvaluated:false,newPhysicsSteps:0}};return clone(this.output);}
 inspect(){return clone({id:ASSEMBLY_ID,version:ASSEMBLY_VERSION,config:this.config,epoch:this.epoch,selection:this.selection,lastFrame:this.lastFrame,lastImage:this.lastImage,lastTime:this.lastTime,lastMeasurementTime:this.lastMeasurementTime,latchedReason:this.latchedReason,state:this.state,captureCount:this.captureRegistry.size,counters:this.counters,planner:this.planner?.inspect()??null});}
}
export function createAssembly(config){return new Assembly(config);}
