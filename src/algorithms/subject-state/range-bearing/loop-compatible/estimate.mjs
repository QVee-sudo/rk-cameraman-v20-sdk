import {TargetEstimate} from '../../../perception/measurements/loop-compatible/target-estimate.mjs';
import {predict,correct} from './kalman.mjs';
import {CONFIGURATIONS,SELECTED_CONFIGURATION} from './parameters.mjs';
const clone=x=>structuredClone(x);
export class CVEstimate {
 constructor(parameters=CONFIGURATIONS[SELECTED_CONFIGURATION]){this.parameters=parameters;this.reset();}
 reset(){this.decoder=new TargetEstimate({predictionSeconds:.8});this.posterior=null;this.accepted=0;this.clips=0;}
 update({time,observation:o}){
  // Original TargetEstimate is the permission/time/association/geometry decoder.
  // Its position is already age-compensated: undo THAT compensation to recover
  // the accepted capture point before updating the capture-time KF posterior.
  const d=this.decoder.update({time,observation:o}),t=Number.isFinite(d.positionTimestamp)?d.positionTimestamp:Number.isFinite(d.age)?time-d.age:null,p=this.parameters;
  const sourceNew=!!d.position&&Number.isFinite(t)&&(!this.posterior||t>this.posterior.time)&&(d.rangeSource!=='measurement'||d.measurement?.accepted===true);
  if(sourceNew){
   const age=time-t,raw={x:d.position.x-d.velocity.x*age,z:d.position.z-d.velocity.z*age};
   let variance=0,ux=0,uz=0;
   if(d.rangeSource==='measurement'){
    const m=o.targetMeasurement,std=Number.isFinite(m.rangeStdDevM)?m.rangeStdDevM:p.rangeFallbackStd;
    variance=std**2;ux=(raw.x-m.cameraPose.x)/m.rangeM;uz=(raw.z-m.cameraPose.z)/m.rangeM;
   }
   const floor=p.positionFloorStd**2,R=[[floor+variance*ux*ux,variance*ux*uz],[variance*ux*uz,floor+variance*uz*uz]];
   if(!this.posterior||t-this.posterior.time>.8){this.posterior={time:t,x:[raw.x,raw.z,0,0],P:[[R[0][0],R[0][1],0,0],[R[1][0],R[1][1],0,0],[0,0,p.initialVelocityVariance,0],[0,0,0,p.initialVelocityVariance]],raw,R};}
   else {const prior=predict(this.posterior.x,this.posterior.P,t-this.posterior.time,p.q),next=correct(prior.x,prior.P,[raw.x,raw.z],R);this.posterior={time:t,...next,raw,R};}
   const speed=Math.hypot(this.posterior.x[2],this.posterior.x[3]);
   if(speed>p.maxSpeed){this.posterior.x[2]*=p.maxSpeed/speed;this.posterior.x[3]*=p.maxSpeed/speed;for(const k of [2,3])this.posterior.P[k][k]=Math.max(this.posterior.P[k][k],p.initialVelocityVariance);this.clips++;}
   this.accepted++;
  }
  const located=d.position&&this.posterior&&time-this.posterior.time<=.8;
  const current=located?predict(this.posterior.x,this.posterior.P,time-this.posterior.time,p.q):null;
  return {...d,position:current?{x:current.x[0],y:d.position.y,z:current.x[1]}:null,velocity:current?{x:current.x[2],y:d.velocity.y,z:current.x[3]}:{x:0,y:0,z:0},positionTimestamp:this.posterior?.time??null,age:this.posterior?time-this.posterior.time:d.age,
   filter:{kind:'cv-kf',stateOrder:['x','z','vx','vz'],posterior:this.posterior?clone(this.posterior):null,queryTime:time,queryState:current?clone(current.x):null,queryCovariance:current?clone(current.P):null,accepted:this.accepted,speedClips:this.clips,parameters:clone(p),assumptions:'Horizontal continuous white acceleration; radial public range variance plus isotropic floor; exact direction/capture pose only in this synthetic experiment, no identity probability or general attitude covariance.'}};
 }
}
export function createEstimate(method,configuration=SELECTED_CONFIGURATION){if(method==='ema')return new TargetEstimate({predictionSeconds:.8});if(method!=='cv-kf'||!CONFIGURATIONS[configuration])throw new TypeError('invalid CT2 estimator/configuration');return new CVEstimate(CONFIGURATIONS[configuration]);}
