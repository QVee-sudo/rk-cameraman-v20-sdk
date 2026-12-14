"""Three explicit subject-distance sources; no planning or access to private truth."""
import math
import numpy as np
from geometry import depth_measurement

BACKENDS=('native_depth','height_prior','learned_depth')

def measurement_from_z(z,K,bbox,camera,captured_at):
    if not math.isfinite(z) or z<=0:return None
    x,y,w,h=map(float,bbox);u=x+w/2-.5;v=y+h/2-.5
    ray=np.array([(u-K[0,2])/K[0,0],-(v-K[1,2])/K[1,1],1.],dtype=float)
    norm=float(np.linalg.norm(ray));ray/=norm
    return dict(version='1.0',targetId='primary',reference='torso-center',source='external-result',timestamp=captured_at,deliveredAt=captured_at,valid=True,invalidReason=None,frame='camera-local-ruf',rangeM=float(z*norm),bearing=dict(zip(('x','y','z'),map(float,ray))),cameraPose=camera,rangeStdDevM=None)

def subject_range(backend,bbox,K,camera,captured_at,*,native_depth=None,learned=None,height_prior_m=1.7,image_shape=None,image_sha=None):
    if backend not in BACKENDS:raise ValueError('RANGING_BACKEND')
    report=dict(backend=backend,valid=False,zM=None,sourceTime=captured_at,uncertainty='NOT_CALIBRATED',scaleCalibration='NONE')
    if bbox is None:return None,dict(report,reason='no-public-subject-box')
    box=list(map(float,bbox));K=np.asarray(K,dtype=float)
    if len(box)!=4 or not all(math.isfinite(v) for v in box) or box[2]<=0 or box[3]<=0 or K.shape!=(3,3) or not np.isfinite(K).all() or min(K[0,0],K[1,1])<=0:raise ValueError('PUBLIC_RANGE_INPUT')
    if backend=='native_depth':
        measurement,detail=depth_measurement(native_depth,K,box,camera,captured_at)
        return measurement,dict(report,valid=measurement is not None,zM=detail.get('z'),detail=detail,source='native-optical-Z-surface-ROI')
    if backend=='height_prior':
        if not math.isfinite(height_prior_m) or height_prior_m<=0:raise ValueError('HEIGHT_PRIOR')
        z=float(K[1,1]*height_prior_m/box[3]);detail=dict(assumedHeightM=height_prior_m,bboxHeightPx=box[3],assumptions='upright full-height subject; no compensation for truncation, pose, pitch or individual height')
    else:
        if not learned or learned.get('imageSHA256')!=image_sha or learned.get('shape')!=list(image_shape) or learned.get('bboxPixels')!=box or learned.get('capturedAt')!=captured_at:raise ValueError('LEARNED_RANGE_SOURCE_BINDING')
        if not learned.get('valid'):return None,dict(report,reason='insufficient-public-roi-learned-depth',detail=learned)
        z=learned['zM'];detail=learned
    measurement=measurement_from_z(z,K,box,camera,captured_at)
    return measurement,dict(report,valid=measurement is not None,zM=z if measurement else None,detail=detail,source='height-prior' if backend=='height_prior' else 'learned-metric-optical-Z-surface-ROI')
