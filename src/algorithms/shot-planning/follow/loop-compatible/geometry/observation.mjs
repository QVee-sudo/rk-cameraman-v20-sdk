import {measurementObservation} from '../../../../perception/measurements/loop-compatible/observation-input.mjs';
// Read ONLY allowed fields. In visual mode, never touch a hidden position field.
export function normalizeObservation(o,calibration,subjectId,previousMode){
 if(!o)return {observation:previousMode==='measurement'?{valid:false,targetId:subjectId,targetMeasurement:null}:{valid:false},mode:null,associationError:false};
 if(Object.hasOwn(o,'targetId')&&o.targetId!==subjectId)return {observation:{valid:false},mode:null,associationError:true};
 if(o.source==='simulation-truth')return {mode:'ideal',associationError:false,observation:{kind:'ideal',timestamp:o.timestamp,valid:o.valid===true&&Number.isFinite(o.timestamp)&&o.timestamp>=0,position:o.position?{x:o.position.x,y:o.position.y,z:o.position.z}:null}};
 if(Object.hasOwn(o,'targetId')||Object.hasOwn(o,'targetMeasurement'))return {mode:'measurement',associationError:false,observation:measurementObservation(o,calibration)};
 return {mode:'visual',associationError:false,observation:{kind:'visual',timestamp:o.timestamp,valid:o.valid===true,bbox:o.bbox?{x:o.bbox.x,y:o.bbox.y,w:o.bbox.w,h:o.bbox.h}:null,camera:o.camera?{x:o.camera.x,y:o.camera.y,z:o.camera.z,yaw:o.camera.yaw,pitch:o.camera.pitch}:null,calibration}};
}
