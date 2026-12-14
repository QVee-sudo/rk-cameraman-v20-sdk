import ast,math,sys,types,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[2]
PROFILES=ROOT/'config/follow_runtime'
sys.path[:0]=[str(ROOT/'src/adapters/ros2/unified_follow'),str(ROOT/'src/adapters/mujoco/camp')]
from configuration import config_id,load_profile,validate
# Test the actual pure ROI function without importing the unrelated SciPy pose API
# on the scheduling-only Windows host. Full module imports are checked on Linux.
source=ROOT/'src/adapters/mujoco/camp/geometry.py';tree=ast.parse(source.read_bytes());functions=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='depth_measurement'];assert len(functions)==1
module=types.ModuleType('geometry');module.__dict__.update(math=math,np=np);exec(compile(ast.Module(body=functions,type_ignores=[]),str(source),'exec'),module.__dict__)
with patch.dict(sys.modules,{'geometry':module}):
 from subject_ranging import subject_range
 from geometry import depth_measurement

class RangingProfiles(unittest.TestCase):
 def test_legacy_profiles_preserve_parameters_and_config_id(self):
  for name in ('server_lockstep','ros_time','ros_time_follow','ros_time_follow_2m'):
   path=PROFILES/f'{name}.yaml'
   raw=yaml.safe_load(path.read_text(encoding='utf-8'))['/**']['ros__parameters']
   self.assertNotIn('ranging_backend',raw)
   self.assertEqual(load_profile(path)['scheme'],'native_depth')
   for scheme in ('native_depth','rgb_2d'):
    with self.subTest(profile=name,scheme=scheme):
     expected=dict(raw,scheme=scheme)
     actual=load_profile(path,scheme)
     self.assertEqual(actual,expected)
     self.assertEqual(config_id(actual),config_id(expected))

 def test_ranging_profiles_change_only_backend_and_id(self):
  native=load_profile(PROFILES/'ranging_native_depth.yaml')
  self.assertEqual(native['scheme'],'native_depth')
  self.assertEqual(native['ranging_backend'],'native_depth')
  self.assertEqual(native['subject_height_prior_m'],1.7)
  for backend in ('height_prior','learned_depth'):
   with self.subTest(backend=backend):
    path=PROFILES/f'ranging_{backend}.yaml'
    cfg=load_profile(path)
    self.assertNotEqual(cfg['profile_id'],native['profile_id'])
    self.assertEqual(cfg,dict(native,profile_id=cfg['profile_id'],ranging_backend=backend))
    self.assertNotEqual(config_id(native),config_id(dict(native,ranging_backend=backend)))
    with self.assertRaisesRegex(ValueError,'METRIC_BACKEND_REQUIRES_COMMON_3D_GOAL'):
     load_profile(path,'rgb_2d')

 def test_invalid_configuration_never_selects_another_backend(self):
  cfg=load_profile(PROFILES/'ranging_height_prior.yaml')
  for backend in (None,'auto','rgb_2d'):
   with self.subTest(backend=backend),self.assertRaisesRegex(ValueError,'RANGING_BACKEND'):
    validate(dict(cfg,ranging_backend=backend))
  for height in (True,0.,float('nan'),float('inf'),3.1):
   with self.subTest(height=height),self.assertRaisesRegex(ValueError,'SUBJECT_HEIGHT_PRIOR'):
    validate(dict(cfg,subject_height_prior_m=height))

class NoDepth:
 def __array__(self,*a,**kw):raise AssertionError('RGB backend read native depth')
class Tests(unittest.TestCase):
 def setUp(self):self.K=np.array([[100.,0,50],[0,100.,50],[0,0,1]]);self.box=[40.,30.,20.,40.];self.pose=dict(x=0.,y=0.,z=0.,yaw=0.,pitch=0.)
 def test_native_unchanged(self):
  depth=np.full((100,100),5.,dtype=np.float32);a,b=subject_range('native_depth',self.box,self.K,self.pose,1.,native_depth=depth);old,detail=depth_measurement(depth,self.K,self.box,self.pose,1.);self.assertEqual(a,old);self.assertEqual(b['zM'],detail['z'])
 def test_native_half_support_then_missing_without_fallback(self):
  # Only the 4 by 8 centre patch counts. The surrounding pixels stay valid.
  depth=np.full((100,100),9.,dtype=np.float32)
  depth[46:50,48:52]=5.
  depth[50:54,48:52]=[0.,-1.,np.nan,np.inf]
  m,r=subject_range('native_depth',self.box,self.K,self.pose,1.,native_depth=depth)
  self.assertEqual(m['source'],'sim-sensor')
  self.assertEqual(r['zM'],5.)
  depth[46,48]=np.nan
  m,r=subject_range('native_depth',self.box,self.K,self.pose,2.,native_depth=depth)
  self.assertIsNone(m)
  self.assertFalse(r['valid'])
  self.assertIsNone(r['zM'])
  self.assertEqual(r['detail']['reason'],'insufficient-public-roi-depth')
 def test_height_does_not_read_depth(self):
  m,r=subject_range('height_prior',self.box,self.K,self.pose,1.,native_depth=NoDepth());self.assertAlmostEqual(r['zM'],4.25);self.assertEqual(m['source'],'external-result');self.assertIsNone(m['rangeStdDevM'])
 def test_learned_has_source_binding_no_native(self):
  row=dict(valid=True,zM=6.,shape=[100,100],imageSHA256='a',bboxPixels=self.box,capturedAt=1.)
  m,r=subject_range('learned_depth',self.box,self.K,self.pose,1.,native_depth=NoDepth(),learned=row,image_shape=(100,100),image_sha='a');self.assertEqual(r['zM'],6.);self.assertEqual(m['timestamp'],1.)
  with self.assertRaisesRegex(ValueError,'SOURCE_BINDING'):subject_range('learned_depth',self.box,self.K,self.pose,1.,learned=row,image_shape=(100,100),image_sha='wrong')
 def test_missing_is_not_native_fallback(self):
  row=dict(valid=False,zM=None,shape=[100,100],imageSHA256='a',bboxPixels=self.box,capturedAt=1.)
  m,r=subject_range('learned_depth',self.box,self.K,self.pose,1.,native_depth=NoDepth(),learned=row,image_shape=(100,100),image_sha='a');self.assertIsNone(m);self.assertFalse(r['valid'])
 def test_no_bbox_no_measurement(self):
  for b in ['native_depth','height_prior','learned_depth']:self.assertIsNone(subject_range(b,None,self.K,self.pose,1.,native_depth=NoDepth())[0])
 def test_invalid_backend(self):
  with self.assertRaises(ValueError):subject_range('unknown',self.box,self.K,self.pose,1.)
if __name__=='__main__':unittest.main()
