import {predict,correct} from '../../../../subject-state/range-bearing/loop-compatible/kalman.mjs';
import {CONFIGURATIONS} from '../../../../subject-state/range-bearing/loop-compatible/parameters.mjs';
const K=CONFIGURATIONS.K0,finite=Number.isFinite,id=x=>typeof x==='string'&&x.trim().length>0;
export const point=p=>!!p&&['x','y','z'].every(k=>finite(p[k]));
export const BINDING_FIELDS=Object.freeze(['sessionId','subjectId','sourceId','sourceTrackId','bindingId','reference']);
const canonical=v=>v&&typeof v==='object'?Array.isArray(v)?v.map(canonical):Object.fromEntries(Object.keys(v).sort().map(k=>[k,canonical(v[k])])):v;
export function bindingConfig(value){if(!value||!BINDING_FIELDS.every(k=>id(value[k]))||value.subjectId!=='primary'||value.reference!=='torso-center')throw new TypeError('Explicit complete primary/torso-center subjectBinding required');return Object.fromEntries(BINDING_FIELDS.map(k=>[k,value[k]]));}
export class AuxiliaryEstimate{
 constructor(binding){this.binding=structuredClone(binding);this.reset();}
 reset(){this.posterior=null;this.sample=null;this.lastCapturedAt=null;this.seen=new Map();this.accepted=0;this.conflict=null;this.status='missing';this.reason='auxiliary-missing';this.rejects=0;}
 reject(reason,{clear=false,conflict=false}={}){this.status=conflict?'conflict':'rejected';this.reason=reason;this.rejects++;if(clear)this.posterior=this.sample=null;if(conflict)this.conflict=reason;}
 update(m,time,task){
  this.status='missing';this.reason='communication-silence';if(this.conflict){this.status='conflict';this.reason=this.conflict;return this.query(time);}
  if(!m)return this.query(time);
  if(!this.binding||task?.sessionId!==this.binding.sessionId||!BINDING_FIELDS.every(k=>m[k]===this.binding[k])){this.reject('auxiliary-binding-conflict',{clear:true,conflict:true});return this.query(time);}
  if(m.schema!=='subject-position-observation/0.1'||!id(m.measurementId)||!finite(m.capturedAt)||!finite(m.receivedAt)||m.capturedAt<0||m.capturedAt>m.receivedAt||m.receivedAt>time||m.frameId!=='world'||m.reference!=='torso-center'){this.reject('auxiliary-schema-time-or-frame-invalid',{clear:true});return this.query(time);}
  const sig=JSON.stringify(canonical(m));if(this.seen.has(m.measurementId)){if(this.seen.get(m.measurementId)!==sig)this.reject('measurement-id-mutated',{clear:true,conflict:true});else{this.status='duplicate';this.reason='duplicate-measurement-id';}return this.query(time);}
  this.seen.set(m.measurementId,sig);if(this.seen.size>1024)this.seen.delete(this.seen.keys().next().value);
  if(this.lastCapturedAt!==null&&m.capturedAt<=this.lastCapturedAt){this.reject('duplicate-or-out-of-order-capture');return this.query(time);}
  this.lastCapturedAt=m.capturedAt; // Clearing an invalid position must not erase capture order.
  if(time-m.capturedAt>.8){this.reject('auxiliary-expired');return this.query(time);}
  if(m.valid!==true||m.invalidReason!==null||!point(m.position)||m.stdM!==undefined&&m.stdM!==null&&(!finite(m.stdM)||m.stdM<0)){this.reject('auxiliary-invalid-or-incomplete',{clear:true});return this.query(time);}
  const publicStd=finite(m.stdM)?m.stdM:null,variance=(publicStd??K.rangeFallbackStd)**2+K.positionFloorStd**2,R=[[variance,0],[0,variance]],p=m.position;
  if(!finite(variance)){this.reject('auxiliary-uncertainty-overflow',{clear:true});return this.query(time);}
  const previousPosterior=this.posterior;try{
  if(!this.posterior||m.capturedAt-this.posterior.time>.8){this.posterior={time:m.capturedAt,x:[p.x,p.z,0,0],P:[[variance,0,0,0],[0,variance,0,0],[0,0,K.initialVelocityVariance,0],[0,0,0,K.initialVelocityVariance]]};}
  else{const prior=predict(this.posterior.x,this.posterior.P,m.capturedAt-this.posterior.time,K.q),next=correct(prior.x,prior.P,[p.x,p.z],R);this.posterior={time:m.capturedAt,...next};}
  if(!this.posterior.x.every(finite)||!this.posterior.P.every(row=>row.every(finite)))throw new RangeError('nonfinite posterior');
  }catch{this.posterior=previousPosterior;this.reject('auxiliary-numeric-update-invalid',{clear:true});return this.query(time);}
  const v=Math.hypot(this.posterior.x[2],this.posterior.x[3]);if(v>K.maxSpeed){this.posterior.x[2]*=K.maxSpeed/v;this.posterior.x[3]*=K.maxSpeed/v;for(const k of [2,3])this.posterior.P[k][k]=Math.max(this.posterior.P[k][k],K.initialVelocityVariance);}
  this.sample={capturedAt:m.capturedAt,receivedAt:m.receivedAt,position:{...p},stdM:publicStd,sourceId:m.sourceId,measurementId:m.measurementId};this.accepted++;this.status='accepted';this.reason='bound-world-same-point';return this.query(time);
 }
 query(time){const age=this.sample?time-this.sample.capturedAt:null,valid=!!this.posterior&&finite(age)&&age>=0&&age<=.8&&!this.conflict,current=valid?predict(this.posterior.x,this.posterior.P,age,K.q):null;
  return {valid,position:current?{x:current.x[0],y:this.sample.position.y,z:current.x[1]}:null,velocity:current?{x:current.x[2],y:0,z:current.x[3]}:{x:0,y:0,z:0},capturedAt:this.sample?.capturedAt??null,age,sourceId:this.sample?.sourceId??this.binding?.sourceId??null,kind:valid?(age===0?'measured':'predicted'):'unknown',uncertainty:{available:this.sample?.stdM!==null&&this.sample?.stdM!==undefined,stdM:this.sample?.stdM??null},filter:{kind:'ap1-auxiliary-horizontal-cv-k0-math',accepted:this.accepted,posterior:this.posterior?structuredClone(this.posterior):null,queryCovariance:current?.P??null,assumedStdM:this.sample?.stdM??K.rangeFallbackStd,assumptions:'Isotropic public per-axis std plus original .01m floor; missing std uses explicit .2m assumption, not precision. Original K0 untouched; new channel, no multi-source fusion. Height last measured, vertical velocity not estimated.'},channel:{status:this.status,reason:this.reason,conflict:this.conflict,rejects:this.rejects}};
 }
 inspect(){return {posterior:this.posterior?structuredClone(this.posterior):null,sample:this.sample?structuredClone(this.sample):null,accepted:this.accepted,seenIds:this.seen.size,conflict:this.conflict,status:this.status,reason:this.reason};}
}
