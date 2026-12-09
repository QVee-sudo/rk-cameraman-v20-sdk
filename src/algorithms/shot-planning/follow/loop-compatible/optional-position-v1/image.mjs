const finite=Number.isFinite;
const box=b=>b&&['x','y','w','h'].every(k=>finite(b[k]))&&b.w>0&&b.h>0&&b.x>=0&&b.y>=0&&b.x+b.w<=1+1e-9&&b.y+b.h<=1+1e-9;
export class ImageState{
 reset(){this.last=null;this.reason='image-missing';this.associationConflict=false;}
 constructor(){this.reset();}
 update(o,time,subjectId){this.associationConflict=false;if(o){if(Object.hasOwn(o,'targetId')&&o.targetId!==subjectId){this.last={timestamp:time,status:'not-visible',bbox:null};this.reason='image-subject-conflict';this.associationConflict=true;}
  else if(!finite(o.timestamp)||o.timestamp<0||o.timestamp>time){this.last=null;this.reason='image-time-invalid';}
  else if(o.valid!==true){this.last={timestamp:o.timestamp,status:'not-visible',bbox:null};this.reason='explicit-image-invalid';}
  else if(!this.last||o.timestamp>this.last.timestamp){if(box(o.bbox)){this.last={timestamp:o.timestamp,status:'visible',bbox:{x:o.bbox.x,y:o.bbox.y,w:o.bbox.w,h:o.bbox.h},camera:o.camera?structuredClone(o.camera):null};this.reason='valid-image-box';}else{this.last={timestamp:o.timestamp,status:'unknown',bbox:null};this.reason='image-box-invalid-or-unavailable';}}
 }
 const age=this.last?time-this.last.timestamp:null,fresh=finite(age)&&age>=0&&age<=.2;return {status:fresh?this.last.status:'unknown',bbox:fresh&&this.last.status==='visible'?structuredClone(this.last.bbox):null,capturedAt:this.last?.timestamp??null,age,reason:fresh?this.reason:this.last?'image-expired':this.reason,associationConflict:this.associationConflict};}
}
