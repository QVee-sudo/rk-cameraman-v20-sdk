import {AuxiliaryEstimate} from '../optional-position-v1/auxiliary.mjs';
import {predict,correct} from '../../../../subject-state/range-bearing/loop-compatible/kalman.mjs';
import {FIXED} from './parameters.mjs';
const finite=Number.isFinite,clone=structuredClone;
export function verticalPredict(s,dt,q){if(!finite(dt)||dt<0||!finite(q)||q<0)throw Error('Invalid vertical CV interval');const P=s.P,d=dt;return{x:[s.x[0]+d*s.x[1],s.x[1]],P:[[P[0][0]+d*(P[0][1]+P[1][0])+d*d*P[1][1]+q*d**3/3,P[0][1]+d*P[1][1]+q*d*d/2],[P[1][0]+d*P[1][1]+q*d*d/2,P[1][1]+q*d]]};}
export function verticalCorrect(prior,value,variance){const P=prior.P,S=P[0][0]+variance;if(!finite(S)||S<=0)throw Error('Invalid vertical innovation');const K=[P[0][0]/S,P[1][0]/S],innovation=value-prior.x[0],A=[[1-K[0],0],[-K[1],1]],out=Array.from({length:2},()=>[0,0]);for(let i=0;i<2;i++)for(let j=0;j<2;j++){for(let k=0;k<2;k++)for(let l=0;l<2;l++)out[i][j]+=A[i][k]*P[k][l]*A[j][l];out[i][j]+=K[i]*variance*K[j];}const off=(out[0][1]+out[1][0])/2;out[0][1]=out[1][0]=off;return{x:[prior.x[0]+K[0]*innovation,prior.x[1]+K[1]*innovation],P:out};}
export class SpatialEstimate extends AuxiliaryEstimate{
 constructor(binding,parameters){super(binding);this.parameters=parameters;}
 reset(){super.reset();this.smooth=null;this.speedClips=0;}
 update(packet,time,task){const accepted=this.accepted;super.update(packet,time,task);if(!this.sample||!this.posterior)this.smooth=null;
  if(this.accepted>accepted){const sample=this.sample,stamp=sample.capturedAt,std=sample.stdM??FIXED.fallbackStd,R=std*std+FIXED.floorStd**2,p=sample.position;try{
   if(!this.smooth||stamp-this.smooth.time>FIXED.supportSeconds){this.smooth={time:stamp,h:{x:[p.x,p.z,0,0],P:[[R,0,0,0],[0,R,0,0],[0,0,FIXED.initialVelocityVariance,0],[0,0,0,FIXED.initialVelocityVariance]]},v:{x:[p.y,0],P:[[R,0],[0,FIXED.initialVelocityVariance]]}};}
   else{const dt=stamp-this.smooth.time,h=predict(this.smooth.h.x,this.smooth.h.P,dt,this.parameters.q),v=verticalPredict(this.smooth.v,dt,this.parameters.q);this.smooth={time:stamp,h:correct(h.x,h.P,[p.x,p.z],[[R,0],[0,R]]),v:verticalCorrect(v,p.y,R)};}
   if(![...this.smooth.h.x,...this.smooth.v.x,...this.smooth.h.P.flat(),...this.smooth.v.P.flat()].every(finite))throw Error('Nonfinite spatial posterior');const speed=Math.hypot(this.smooth.h.x[2],this.smooth.h.x[3],this.smooth.v.x[1]);if(speed>FIXED.maxSpeed){this.smooth.h.x[2]*=FIXED.maxSpeed/speed;this.smooth.h.x[3]*=FIXED.maxSpeed/speed;this.smooth.v.x[1]*=FIXED.maxSpeed/speed;for(const k of [2,3])this.smooth.h.P[k][k]=Math.max(this.smooth.h.P[k][k],FIXED.initialVelocityVariance);this.smooth.v.P[1][1]=Math.max(this.smooth.v.P[1][1],FIXED.initialVelocityVariance);this.speedClips++;}
  }catch{this.smooth=null;this.reject('ap2-spatial-update-invalid',{clear:true});}}
  return this.query(time);
 }
 query(time){const original=super.query(time),available=original.valid&&this.smooth,age=available?time-this.smooth.time:null,h=available?predict(this.smooth.h.x,this.smooth.h.P,age,this.parameters.q):null,v=available?verticalPredict(this.smooth.v,age,this.parameters.q):null;
  return{...original,valid:!!available,position:available?{x:h.x[0],y:v.x[0],z:h.x[1]}:null,velocity:available?{x:h.x[2],y:v.x[1],z:h.x[3]}:{x:0,y:0,z:0},kind:available?(age===0?'measured':'predicted'):'unknown',filter:{kind:'ap2-independent-xyz-cv',configuration:this.parameters?.id??null,parameters:this.parameters?clone(this.parameters):null,posterior:this.smooth?clone(this.smooth):null,queryTime:time,queryHorizontalCovariance:h?.P??null,queryVerticalCovariance:v?.P??null,accepted:this.accepted,speedClips:this.speedClips,assumedStdM:this.sample?.stdM??FIXED.fallbackStd,assumptions:'AP2-only estimation. Fixed scalar processq, independent horizontal4D and vertical2D CV/Joseph; public per-axisstd+original.01m floor, missingstd explicitly assumed.2m. Permission/binding/capture validation inherited from frozen AP1. Query not measurement, covariance not identity or safety confidence.'}};
 }
 inspect(){return {...super.inspect(),spatial:this.smooth?clone(this.smooth):null,configuration:this.parameters?.id??null};}
}
