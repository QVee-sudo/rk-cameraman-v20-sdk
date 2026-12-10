"""Decode MuJoCo3.3.7 reverse-Z far-plane representation, not geometric GT."""
import math
import numpy as np

def no_return_depth(near_m,far_m):
 if not math.isfinite(near_m) or not math.isfinite(far_m) or not 0<near_m<far_m:raise ValueError('Clipping planes')
 far=np.float32(far_m);near=np.float32(near_m)
 c=-(far+near)/(far-near);d=-(np.float32(2)*far*near)/(far-near)
 c=np.float32(-.5)*c-np.float32(.5);d=np.float32(-.5)*d
 return np.float32(np.float64(d)/np.float64(c))

def deliver_depth(raw,near_m,far_m):
 a=np.asarray(raw,dtype='<f4').copy();background=no_return_depth(near_m,far_m)
 # A return at the clipping plane is indistinguishable from an empty depth buffer.
 cutoff=np.nextafter(background,np.float32(-np.inf),dtype=np.float32)
 invalid=~np.isfinite(a)|(a<=near_m)|(a>=cutoff)
 a[invalid]=np.nan
 return a,dict(nearPlaneM=float(near_m),farPlaneM=float(far_m),encodedNoReturnM=float(background),invalidPixels=int(np.count_nonzero(invalid)),totalPixels=int(a.size),policy='ReverseZ-buffer-zero from installed renderer projection; one float32 ULP boundary',rawUnchanged=True)
