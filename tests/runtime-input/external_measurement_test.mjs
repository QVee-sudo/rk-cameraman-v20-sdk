import test from 'node:test';
import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import {createAssembly} from '../../src/algorithms/pipeline/assembly/index.mjs';

const sessionId='ranging-test';
const camera={x:0,y:1,z:0,yaw:0,pitch:0};
const selection={selectionId:'s',logicalSubjectId:'p',streamId:'rgb',frameIndex:0,
  initializationSource:'manual',initBoxPixels:[35,20,30,60]};
const external={enableExternalMeasurement:true};

function core(opts={}){
  const a=createAssembly({sessionId,expectedClass:'person',clockMode:'lockstep-functional',...opts});
  a.select(selection);
  return a;
}

function sample(frameIndex=1,time=1,source='external-result'){
  const frame={schema:'v1-rgb-frame/0.1',runId:sessionId,streamId:'rgb',frameIndex,
    imageSha256:frameIndex.toString(16).padStart(64,'0'),width:100,height:100,capturedAtSimSeconds:time,
    colorSpace:'sRGB',channelOrder:'RGB',captureMode:'offline-render-capture',sourceFPS:{numerator:15,denominator:1}};
  const sourceFrame={runId:frame.runId,streamId:frame.streamId,frameIndex,imageSha256:frame.imageSha256,
    capturedAtSimSeconds:time,bboxPixels:[...selection.initBoxPixels]};
  const result={schema:'v1-model-result/0.1',...structuredClone(sourceFrame),modelRunId:'m',backend:'stark',
    status:'ok',state:'tracked',sourceFrameIndex:frameIndex,selectionId:'s',logicalSubjectId:'p'};
  const measurement={version:'1.0',targetId:'primary',reference:'torso-center',source,timestamp:time,deliveredAt:time,
    valid:true,invalidReason:null,frame:'camera-local-ruf',rangeM:5,rangeStdDevM:null,
    bearing:{x:0,y:0,z:1},cameraPose:{...camera}};
  return {delivery:{frame,result},measurementDelivery:{selectionId:'s',logicalSubjectId:'p',sourceFrame,measurement}};
}

function step(a,input,time=1){
  if(input.delivery)a.registerCapture(input.delivery.frame,{cameraPose:camera});
  return a.step({...input,time,dt:1/60,self:{camera,speed:0},capabilities:{maxSpeed:1,maxAccel:.3,
    cameraHeight:{fixed:1},camera:{verticalFov:1,aspect:1},
    continuousReference:{version:'1.0',maxForecastSeconds:.5,referenceTTL:.15}}});
}

function rejected(out){
  assert.equal(out.observation.targetMeasurement,null);
  assert.equal(out.diagnostics.counters.newMeasurements,0);
  assert.equal(out.planner.subjectState.location.valid,false);
  assert.equal(out.reference,null);
}

test('external result needs explicit permission and cannot authorize simulator input',()=>{
  rejected(step(core(),sample()));
  rejected(step(core({enableSimMeasurement:true}),sample()));
  for(const source of ['sim-sensor','sim-oracle'])rejected(step(core(external),sample(1,1,source)));
  const out=step(core(external),sample());
  assert.equal(out.diagnostics.worldSource,'explicit-external-measurement-only');
  assert.equal(out.observation.targetMeasurement.source,'external-result');
  assert.equal(out.diagnostics.counters.newMeasurements,1);
  assert.equal(out.planner.subjectState.location.valid,true);
  assert.equal(out.reference.sourceTime,1);
});

test('legacy simulator DTO still works independently of current image delivery',()=>{
  for(const source of ['sim-sensor','sim-oracle']){
    const a=core({enableSimMeasurement:true});
    const {delivery,measurementDelivery}=sample(1,1,source);
    delete measurementDelivery.sourceFrame;
    step(a,{delivery});
    const out=step(a,{measurementDelivery},1+1/60);
    assert.equal(out.observation.targetMeasurement.source,source);
    assert.equal(out.diagnostics.worldSource,'explicit-sim-measurement-only');
    assert.equal(out.diagnostics.counters.newMeasurements,1);
  }
});

test('ignored images cannot deliver an external range even with current selection labels',()=>{
  for(const [reason,mutate] of [
    ['old-selection-ignored',v=>{v.delivery.result.selectionId='old';}],
    ['other-stream-ignored',v=>{v.delivery.frame.streamId=v.delivery.result.streamId=v.measurementDelivery.sourceFrame.streamId='other';}],
    ['out-of-order-ignored',v=>{v.delivery.frame.frameIndex=v.delivery.result.frameIndex=v.delivery.result.sourceFrameIndex=v.measurementDelivery.sourceFrame.frameIndex=1;}],
    ['duplicate-no-refresh',v=>Object.assign(v,sample(2,1))],
  ]){
    const a=core(external);
    step(a,{delivery:sample(2,1).delivery});
    const v=sample(3,1+1/60);
    mutate(v);
    const out=step(a,v,1+1/60);
    assert.equal(out.diagnostics.ingestion,reason);
    rejected(out);
    assert.equal(a.inspect().lastMeasurementTime,null);
    assert.equal(step(a,sample(4,1+2/60),1+2/60).diagnostics.counters.newMeasurements,1);
  }
});

test('uninitialized, missing and expired frames do not admit external measurements',()=>{
  const v=sample();
  v.delivery.result.state='uninitialized';
  rejected(step(core(external),v));
  rejected(step(core(external),sample(),1.3));
  const a=core(external);
  step(a,{delivery:sample().delivery});
  rejected(step(a,{measurementDelivery:sample().measurementDelivery},1+1/60));
});

test('external range must match selected subject, frame, box, pose and acquisition time',()=>{
  for(const mutate of [
    d=>{d.selectionId='old';},d=>{d.logicalSubjectId='other';},d=>{delete d.sourceFrame;},
    d=>{d.sourceFrame.runId='previous';},d=>{d.sourceFrame.streamId='other';},
    d=>{d.sourceFrame.imageSha256='b'.repeat(64);},d=>{d.sourceFrame.frameIndex=0;},
    d=>{d.sourceFrame.bboxPixels[0]++;},d=>{d.sourceFrame.capturedAtSimSeconds=.99;},
    d=>{d.measurement.timestamp=.99;},d=>{d.measurement.timestamp=1.01;},
    d=>{d.measurement.deliveredAt=.99;},d=>{d.measurement.deliveredAt=1.01;},
    d=>{d.measurement.cameraPose.x=1;},d=>{d.measurement.targetId='other';}
  ]){
    const v=sample();
    mutate(v.measurementDelivery);
    const a=core(external);
    rejected(step(a,v));
    assert.equal(a.inspect().lastMeasurementTime,null);
  }
});

test('a rejected range cannot refresh an earlier accepted position',()=>{
  const a=core(external);
  step(a,sample());
  const stale=sample(2,1+1/60);
  stale.delivery.result.selectionId='previous';
  stale.measurementDelivery.measurement.rangeM=12;
  const out=step(a,stale,1+1/60);
  assert.equal(out.observation.targetMeasurement,null);
  assert.equal(out.diagnostics.measurementSource,null);
  assert.equal(out.diagnostics.counters.newMeasurements,1);
  assert.equal(out.planner.subjectState.location.capturedAt,1);
  assert.equal(a.inspect().lastMeasurementTime,1);
});

function runPlanner(rows,backend){
  const planner=fileURLToPath(new URL('../../src/adapters/ros2/unified_follow/planner.mjs',import.meta.url));
  const env={...process.env};
  if(backend)env.CAMERAMAN_RANGING_BACKEND=backend;
  else delete env.CAMERAMAN_RANGING_BACKEND;
  const result=spawnSync(process.execPath,[planner],{input:rows.map(r=>JSON.stringify(r)).join('\n')+'\n',
    encoding:'utf8',timeout:5000,windowsHide:true,env});
  assert.equal(result.status,0,result.stderr+result.stdout);
  const replies=result.stdout.trim().split('\n').map(line=>JSON.parse(line));
  assert.equal(replies.length,rows.length);
  return replies.slice(1,-1);
}

function plannerRows(source,mutate){
  const rows=[{op:'init',context:{sessionId,epoch:1},delays:{odometry:0,imu:0,vision:0}}];
  for(let seq=1;seq<=4;seq++){
    const time=1+(seq-1)/60;
    const {delivery,measurementDelivery}=sample(seq,time,source);
    const vision={...delivery,selection:{...selection},measurement:measurementDelivery.measurement,cameraPose:camera};
    mutate(vision,seq);
    const fields={vision,odometry:{self:{camera,speed:0}},imu:{}};
    rows.push({op:'tick',time,messages:Object.entries(fields).map(([channelId,payload])=>({
      channelId,payload,seq,sampledAtMs:Math.floor(time*1000)}))});
  }
  rows.push({op:'close'});
  return rows;
}

test('planner preserves input selection identity for both external backends',()=>{
  const rows=plannerRows('external-result',(v,seq)=>{
    if(seq===2)v.selection.selectionId='old';
    if(seq===3)v.result.selectionId='old';
  });
  for(const backend of ['height_prior','learned_depth']){
    const replies=runPlanner(rows,backend);
    assert.deepEqual(replies.map(r=>r.coreCounters.newMeasurements),[1,1,1,2]);
    assert.deepEqual(replies.map(r=>r.measurementSource),['external-result',null,null,'external-result']);
  }
});

test('planner rejects missing identity, different run and future delivery before stamping arrival',()=>{
  const rows=plannerRows('external-result',(v,seq)=>{
    if(seq===2)delete v.selection;
    if(seq===3)v.result.runId=v.frame.runId='previous-run';
    if(seq===4)v.measurement.deliveredAt+=1;
  });
  assert.deepEqual(runPlanner(rows,'learned_depth').map(r=>r.coreCounters.newMeasurements),[1,1,1,1]);
});

test('planner default remains native and preserves its original reply shape',()=>{
  const rows=plannerRows('sim-sensor',(v,seq)=>{
    if(seq===1){v.result.state='uninitialized';v.result.bboxPixels=null;v.measurement=null;}
    if(seq===3)v.measurement.source='external-result';
  });
  const replies=runPlanner(rows);
  assert.deepEqual(replies.map(r=>r.coreCounters.newMeasurements),[0,1,1,2]);
  assert.deepEqual(replies,runPlanner(rows,'native_depth'));
  assert.ok(replies.every(r=>!Object.hasOwn(r,'worldSource')&&!Object.hasOwn(r,'measurementSource')));
});
