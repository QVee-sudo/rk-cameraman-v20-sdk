export const point=p=>!!p&&['x','y','z'].every(k=>Number.isFinite(p[k]));
export const CAMERA=Object.freeze({distance:6,frameX:.55,frameY:.5,verticalFov:Math.PI/3,aspect:16/9});
export function cameraReference(subject,ray,height,velocity){
 const position={x:subject.x+CAMERA.distance*ray.x,y:height,z:subject.z+CAMERA.distance*ray.z};
 const dx=subject.x-position.x,dz=subject.z-position.z;
 return {position,velocity:{x:velocity.x,y:0,z:velocity.z},orientation:{yaw:Math.atan2(dx,dz)-Math.atan(2*(CAMERA.frameX-.5)*Math.tan(CAMERA.verticalFov/2)*CAMERA.aspect),pitch:Math.atan2(subject.y-position.y,Math.hypot(dx,dz))}};
}
