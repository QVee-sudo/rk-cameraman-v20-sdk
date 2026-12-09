import {RangeEstimate} from './range-estimate.mjs';
// Observation-only estimator for high-level plans. Visual input gives a bearing,
// never an invented depth. No movement model or platform import.
const point=p=>p&&['x','y','z'].every(k=>Number.isFinite(p[k]));
export class TargetEstimate {
 constructor({predictionSeconds=.8,velocityTau=.35,maxTargetSpeed=5}={}) {
  Object.assign(this,{predictionSeconds,velocityTau,maxTargetSpeed});
  this.ranged=new RangeEstimate({predictionSeconds,velocityTau,maxTargetSpeed});this.reset();
 }
 reset(){this.last=null;this.velocity={x:0,y:0,z:0};this.measurementMode=false;this.ranged.reset();}
 update({time,observation:o}) {
  if(this.measurementMode||o&&(['targetId','targetMeasurement'].some(k=>Object.hasOwn(o,k)))) {
   this.measurementMode=true;return this.ranged.update({time,observation:o});
  }
  let m=null;
  if(o?.valid&&Number.isFinite(o.timestamp)&&o.timestamp<=time&&time-o.timestamp<=this.predictionSeconds&&(!this.last||o.timestamp>this.last.time)) {
   if(o.kind==='ideal'&&point(o.position))m={position:{...o.position},bearing:null,rangeSource:'ideal'};
   if(o.kind==='visual') {
    const {bbox:b,camera:c,calibration:k}=o;
    if(b&&['x','y','w','h'].every(n=>Number.isFinite(b[n]))&&b.w>0&&b.h>0&&point(c)&&Number.isFinite(c.yaw)&&Number.isFinite(c.pitch)&&k&&Number.isFinite(k.verticalFov)&&k.verticalFov>0&&k.verticalFov<Math.PI&&Number.isFinite(k.aspect)&&k.aspect>0) {
     const tan=Math.tan(k.verticalFov/2),right=(b.x+b.w/2-.5)*2*tan*k.aspect,up=(.5-b.y-b.h/2)*2*tan;
     const f=Math.cos(c.pitch)-up*Math.sin(c.pitch),y=Math.sin(c.pitch)+up*Math.cos(c.pitch);
     const x=right*Math.cos(c.yaw)+f*Math.sin(c.yaw),z=f*Math.cos(c.yaw)-right*Math.sin(c.yaw);
     m={position:null,bearing:{yaw:Math.atan2(x,z),pitch:Math.atan2(y,Math.hypot(x,z))},rangeSource:'unknown'};
    }
   }
  }
  if(m) {
   const gap=this.last?o.timestamp-this.last.time:Infinity;
   if(m.position&&this.last?.position&&gap<=this.predictionSeconds) {
    const raw={};for(const k of ['x','y','z'])raw[k]=(m.position[k]-this.last.position[k])/gap;
    const scale=Math.min(1,this.maxTargetSpeed/Math.max(1e-9,Math.hypot(raw.x,raw.y,raw.z)));
    const a=this.velocityTau===0?1:1-Math.exp(-gap/this.velocityTau);
    for(const k of ['x','y','z'])this.velocity[k]+=a*(raw[k]*scale-this.velocity[k]);
   } else this.velocity={x:0,y:0,z:0};
   this.last={...m,time:o.timestamp};
  }
  const age=this.last?time-this.last.time:null;
  const state=m?'跟踪':!this.last?'等待观察':age<=this.predictionSeconds?'预测':'搜索';
  const position=this.last?.position&&state!=='搜索'?Object.fromEntries(['x','y','z'].map(k=>[k,this.last.position[k]+this.velocity[k]*age])):null;
  return {state,position,bearing:this.last?.bearing?{...this.last.bearing}:null,velocity:{...this.velocity},age,rangeSource:position?this.last.rangeSource:'unknown'};
 }
}
export {point};
