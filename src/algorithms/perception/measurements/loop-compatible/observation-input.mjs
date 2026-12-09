// Plain-data allowlist for the published optional measurement extension.
const fields=(o,names)=>o==null?null:Object.fromEntries(names.map(k=>[k,o[k]]));
export function measurementObservation(o,calibration) {
 const m=o.targetMeasurement;
 return {kind:'visual',timestamp:o.timestamp,valid:o.valid,targetId:o.targetId,
  bbox:fields(o.bbox,['x','y','w','h']),camera:fields(o.camera,['x','y','z','yaw','pitch']),calibration,
  targetMeasurement:m==null?null:{...fields(m,['version','targetId','reference','source','timestamp','deliveredAt','valid','invalidReason','frame','rangeM','rangeStdDevM']),
   bearing:fields(m.bearing,['x','y','z']),cameraPose:fields(m.cameraPose,['x','y','z','yaw','pitch'])}};
}
