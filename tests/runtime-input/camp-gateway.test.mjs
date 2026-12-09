import test from 'node:test';
import assert from 'node:assert/strict';
import {CampInputGateway} from '../../src/adapters/mujoco/camp/input_gateway.mjs';

test('native simulated sample remains unknown until transport delay, expires from sample time',()=>{
  const g=new CampInputGateway({sessionId:'camp-a'});
  g.enqueue('odometry',1,0,{x:1},0);
  assert.equal(g.advance(19).fields.odometry.valid,false);
  assert.equal(g.advance(20).fields.odometry.ageMs,20);
  const f=g.advance(150).fields.odometry;
  assert.equal(f.valid,false);assert.equal(f.value,null);assert.deepEqual(f.lastKnownValue,{x:1});
});
test('delayed old vision cannot replace new frame or renew its expiry',()=>{
  const g=new CampInputGateway({sessionId:'camp-b'});
  g.enqueue('vision',1,0,{frame:1},0,{delayMs:100});
  g.enqueue('vision',2,50,{frame:2},50,{delayMs:0});
  assert.equal(g.advance(50).fields.vision.seq,2);
  assert.equal(g.advance(100).fields.vision.seq,2);
  assert.equal(g.advance(249).fields.vision.valid,true);
  assert.equal(g.advance(250).fields.vision.valid,false);
});
test('duplicate odometry preserves original source and is counted as rejected',()=>{
  const g=new CampInputGateway({sessionId:'camp-c',delays:{odometry:0}});
  g.enqueue('odometry',1,0,{x:1},0);g.advance(0);
  g.enqueue('odometry',1,0,{x:99},10);const s=g.advance(10);
  assert.equal(s.fields.odometry.value.x,1);assert.equal(s.fields.odometry.sampledAtMs,0);
  assert.equal(g.counts.rejected,1);
});
test('new epoch has no old values and producer mutation cannot alter queued sample',()=>{
  const g=new CampInputGateway({sessionId:'camp-d'});
  const payload={x:1};g.enqueue('odometry',1,0,payload,0);payload.x=99;
  assert.equal(g.advance(20).fields.odometry.value.x,1);
  const fresh=new CampInputGateway({sessionId:'camp-d',epoch:2});
  assert.equal(fresh.advance(0).fields.odometry.status,'unknown');
});
