// Horizontal CV model [x,z,vx,vz]. Matrices are row-major; units m, s.
export const transpose=a=>a[0].map((_,j)=>a.map(r=>r[j]));
export const multiply=(a,b)=>a.map(r=>b[0].map((_,j)=>r.reduce((s,v,k)=>s+v*b[k][j],0)));
const add=(a,b)=>a.map((r,i)=>r.map((v,j)=>v+b[i][j]));
const sym=a=>a.map((r,i)=>r.map((v,j)=>(v+a[j][i])/2));
const I=()=>Array.from({length:4},(_,i)=>Array.from({length:4},(_,j)=>Number(i===j)));
export function predict(x,P,dt,q){
 if(!Number.isFinite(dt)||dt<0||!Number.isFinite(q)||q<0)throw new RangeError('nonnegative finite CV interval/q required');
 const F=[[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]],a=q*dt**3/3,b=q*dt**2/2,c=q*dt;
 const Q=[[a,0,b,0],[0,a,0,b],[b,0,c,0],[0,b,0,c]];
 return {x:[x[0]+dt*x[2],x[1]+dt*x[3],x[2],x[3]],P:sym(add(multiply(multiply(F,P),transpose(F)),Q))};
}
export function correct(x,P,z,R){
 const S=[[P[0][0]+R[0][0],P[0][1]+R[0][1]],[P[1][0]+R[1][0],P[1][1]+R[1][1]]],det=S[0][0]*S[1][1]-S[0][1]*S[1][0];
 if(!Number.isFinite(det)||S[0][0]<=0||S[1][1]<=0||det<=0)throw new RangeError('non-positive innovation covariance');
 const inv=[[S[1][1]/det,-S[0][1]/det],[-S[1][0]/det,S[0][0]/det]],K=multiply(P.map(r=>[r[0],r[1]]),inv),innovation=[z[0]-x[0],z[1]-x[1]];
 const next=x.map((v,i)=>v+K[i][0]*innovation[0]+K[i][1]*innovation[1]),A=I();for(let i=0;i<4;i++){A[i][0]-=K[i][0];A[i][1]-=K[i][1];}
 // Joseph form avoids subtractive covariance loss; never shrink on query.
 return {x:next,P:sym(add(multiply(multiply(A,P),transpose(A)),multiply(multiply(K,R),transpose(K)))),innovation};
}
