// Consumer of docs/observation-contract-v1.md. No provider/simulator/SDK imports.
const finite=Number.isFinite;
const point=p=>p&&['x','y','z'].every(k=>finite(p[k]));
const pose=p=>point(p)&&finite(p.yaw)&&finite(p.pitch);
const id=x=>typeof x==='string'&&x.trim().length>0;
const sources=new Set(['sim-oracle','sim-sensor','external-result']);
const toWorld=(v,c)=>{
 const f=v.z*Math.cos(c.pitch)-v.y*Math.sin(c.pitch);
 return {x:c.x+v.x*Math.cos(c.yaw)+f*Math.sin(c.yaw),
  y:c.y+v.z*Math.sin(c.pitch)+v.y*Math.cos(c.pitch),z:c.z-v.x*Math.sin(c.yaw)+f*Math.cos(c.yaw)};
};
function imageBearing(o,time,ttl) {
 const {bbox:b,camera:c,calibration:k}=o??{};
 if(!o?.valid||!finite(o.timestamp)||o.timestamp>time||time-o.timestamp>ttl||!b||!['x','y','w','h'].every(n=>finite(b[n]))||b.w<=0||b.h<=0||!pose(c)||!k||!finite(k.verticalFov)||k.verticalFov<=0||k.verticalFov>=Math.PI||!finite(k.aspect)||k.aspect<=0)return null;
 const tan=Math.tan(k.verticalFov/2),ray=toWorld({x:(b.x+b.w/2-.5)*2*tan*k.aspect,y:(.5-b.y-b.h/2)*2*tan,z:1},{...c,x:0,y:0,z:0});
 return {yaw:Math.atan2(ray.x,ray.z),pitch:Math.atan2(ray.y,Math.hypot(ray.x,ray.z))};
}
export class RangeEstimate {
 constructor({predictionSeconds=.8,velocityTau=.35,maxTargetSpeed=5}={}) {
  Object.assign(this,{predictionSeconds,velocityTau,maxTargetSpeed});this.reset();
 }
 reset(){this.targetId=null;this.last=null;this.image=null;this.seenTime=null;this.time=null;this.velocity={x:0,y:0,z:0};}
 update({time,observation:o}) {
  if(!finite(time)||this.time!==null&&time<=this.time)throw new RangeError('Range consumer requires monotonic finite control time');
  const associated=id(o?.targetId);
  const changed=associated&&this.targetId!==null&&this.targetId!==o.targetId;
  if(!associated||changed){this.reset();}
  this.time=time;
  if(associated)this.targetId=o.targetId;
  let imageNew=false;
  const bearing=associated?imageBearing(o,time,this.predictionSeconds):null;
  if(bearing&&(!this.image||o.timestamp>this.image.time)){this.image={bearing,time:o.timestamp};imageNew=true;}
  const m=o?.targetMeasurement;
  let status='missing',reason=associated?'measurement-missing':'observation-target-id-missing',accepted=false;
  if(m&&associated) {
   if(m.version!=='1.0') {status='invalid';reason='measurement-version';}
   else if(m.targetId!==this.targetId) {status='invalid';reason='target-id-mismatch';}
   else if(m.reference!=='torso-center') {status='invalid';reason='unsupported-reference';}
   else if(!sources.has(m.source)||m.frame!=='camera-local-ruf') {status='invalid';reason='source-or-frame-invalid';}
   else if(!finite(m.timestamp)||!finite(m.deliveredAt)||m.timestamp<0||m.deliveredAt<m.timestamp||m.deliveredAt>time) {status='invalid';reason='measurement-time-invalid';}
   else if(this.seenTime!==null&&m.timestamp<=this.seenTime) {status='duplicate';reason='duplicate-or-out-of-order';}
   else {
    // Observe capture order even for invalid records; an old value is never new.
    this.seenTime=m.timestamp;
    if(time-m.timestamp>this.predictionSeconds) {status='expired';reason='measurement-expired';}
    else if(m.rangeStdDevM!==null&&(!finite(m.rangeStdDevM)||m.rangeStdDevM<0)) {status='invalid';reason='range-quality-invalid';}
    else if(m.valid!==true||m.invalidReason!==null||!finite(m.rangeM)||m.rangeM<=0) {status='invalid';reason=m.valid===false?'measurement-invalid':'range-value-invalid';}
    else if(m.bearing===null||m.cameraPose===null) {status='incomplete';reason='range-only-insufficient-to-locate';}
    else if(!point(m.bearing)||Math.abs(Math.hypot(m.bearing.x,m.bearing.y,m.bearing.z)-1)>1e-5||!pose(m.cameraPose)) {status='invalid';reason='bearing-or-capture-pose-invalid';}
    else {
     const p=toWorld({x:m.bearing.x*m.rangeM,y:m.bearing.y*m.rangeM,z:m.bearing.z*m.rangeM},m.cameraPose);
     if(!point(p)){status='invalid';reason='transformed-position-invalid';}
     else {
      const gap=this.last?m.timestamp-this.last.time:Infinity;
      if(this.last&&gap<=this.predictionSeconds) {
       const raw={};for(const k of ['x','y','z'])raw[k]=(p[k]-this.last.position[k])/gap;
       const scale=Math.min(1,this.maxTargetSpeed/Math.max(1e-9,Math.hypot(raw.x,raw.y,raw.z)));
       const a=this.velocityTau===0?1:1-Math.exp(-gap/this.velocityTau);
       for(const k of ['x','y','z'])this.velocity[k]+=a*(raw[k]*scale-this.velocity[k]);
      }else this.velocity={x:0,y:0,z:0};
      this.last={position:p,time:m.timestamp,deliveredAt:m.deliveredAt,rangeStdDevM:m.rangeStdDevM};
      accepted=true;status='accepted';reason='same-point-range-bearing-capture-pose';
     }
    }
   }
  }
  const positionAge=this.last?time-this.last.time:null,imageAge=this.image?time-this.image.time:null;
  const located=positionAge!==null&&positionAge<=this.predictionSeconds;
  const imageUsable=imageAge!==null&&imageAge<=this.predictionSeconds;
  const position=located?Object.fromEntries(['x','y','z'].map(k=>[k,this.last.position[k]+this.velocity[k]*positionAge])):null;
  const mode=position?(accepted&&positionAge===0?'measured':'predicted'):'unknown';
  const state=imageNew||accepted&&positionAge===0?'跟踪':position||imageUsable?'预测':this.last||this.image?'搜索':'等待观察';
  return {state,position,bearing:imageUsable?{...this.image.bearing}:null,velocity:located?{...this.velocity}:{x:0,y:0,z:0},
   age:positionAge,rangeSource:position?'measurement':'unknown',targetId:this.targetId,positionState:mode,
   positionTimestamp:this.last?.time??null,imageTimestamp:this.image?.time??null,
   measurement:{status,reason,targetChanged:changed,accepted,captureTime:accepted?m.timestamp:null,deliveredAt:accepted?m.deliveredAt:null,
    positionAge,rangeStdDevM:this.last?.rangeStdDevM??null}};
 }
}
