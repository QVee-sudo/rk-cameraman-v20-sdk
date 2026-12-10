"""Explicit simulated navigation camera calibration; default preserves existing mounting.

The configured sensor is an actual rendered depth camera, not a free-space prior.
Hardware users must supply measured mounting and intrinsics; this is not hardware qualification.
"""
import json,math,os
from pathlib import Path
DEFAULT=dict(schema='navigation-camera-calibration/1',positionBaseM=[.140,0.,-.02742],downPitchDeg=18.,verticalFovDeg=65.,source='original-teammate-default')
def load(path=None):
 path=os.environ.get('CAMERAMAN_NAV_CALIBRATION','') if path is None else path
 c=json.loads(Path(path).read_text()) if path else dict(DEFAULT)
 if set(c)!=set(DEFAULT) or c['schema']!=DEFAULT['schema']:raise ValueError('Camera calibration schema')
 if len(c['positionBaseM'])!=3 or not all(math.isfinite(v) and abs(v)<=1 for v in c['positionBaseM']):raise ValueError('Camera mount')
 if not (0<=c['downPitchDeg']<=85 and 30<=c['verticalFovDeg']<=120):raise ValueError('Camera field of view')
 return c
