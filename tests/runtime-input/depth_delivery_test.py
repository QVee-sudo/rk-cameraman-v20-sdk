"""Simulation depth encoding and opt-in camera/platform configuration."""
import importlib.util,json,math,os,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/adapters/ros2/unified_follow'))
from depth_delivery import deliver_depth,no_return_depth
from configuration import load_profile,validate
spec=importlib.util.spec_from_file_location('navigation_camera_calibration',ROOT/'ros2/rk_cameraman_nav2/rk_cameraman_nav2/navigation_camera_calibration.py')
camera=importlib.util.module_from_spec(spec);spec.loader.exec_module(camera)

class DepthDelivery(unittest.TestCase):
 def test_surfaces_preserved_and_source_not_mutated(self):
  raw=np.array([[1.,2.5],[8.,10.]],dtype='<f4');before=raw.copy();got,proof=deliver_depth(raw,.03,100.)
  np.testing.assert_array_equal(got,raw);np.testing.assert_array_equal(raw,before);self.assertFalse(np.shares_memory(got,raw));self.assertEqual(proof['invalidPixels'],0)
 def test_encoded_empty_buffer_is_unknown_not_free(self):
  background=no_return_depth(.03,100.);raw=np.array([[background,np.inf],[np.nan,0.]],dtype='<f4');got,proof=deliver_depth(raw,.03,100.)
  self.assertTrue(np.isnan(got).all());self.assertEqual(proof['invalidPixels'],4)
 def test_float32_boundary_and_near_are_excluded(self):
  far=no_return_depth(.03,100.);cut=np.nextafter(far,np.float32(-np.inf));surface=np.nextafter(cut,np.float32(-np.inf));raw=np.array([.03,cut,surface],dtype='<f4');got,_=deliver_depth(raw,.03,100.)
  self.assertTrue(np.isnan(got[:2]).all());self.assertEqual(got[2],surface)
 def test_bad_clipping_is_rejected(self):
  for near,far in [(0,100),(2,1),(math.nan,100),(.1,math.inf)]:
   with self.assertRaises(ValueError):no_return_depth(near,far)
 def test_original_camera_is_default(self):
  with patch.dict(os.environ,{},clear=True):value=camera.load()
  self.assertEqual(value['positionBaseM'],[.140,0.,-.02742]);self.assertEqual(value['downPitchDeg'],18.);self.assertEqual(value['verticalFovDeg'],65.)
 def test_explicit_camera_and_invalid_pose(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'camera.json';v=dict(camera.DEFAULT,positionBaseM=[0.,0.,.6],downPitchDeg=45.,verticalFovDeg=88.);p.write_text(json.dumps(v));self.assertEqual(camera.load(p),v)
   v['positionBaseM']=[0.,0.,float('nan')];p.write_text(json.dumps(v))
   with self.assertRaises(ValueError):camera.load(p)
 def test_high_speed_requires_explicit_ros_simulation_declaration(self):
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time.yaml','native_depth')
  with self.assertRaises(ValueError):validate(dict(cfg,max_speed_m_s=2.))
  self.assertEqual(validate(dict(cfg,simulation_speed_limit_m_s=2.3,max_speed_m_s=2.))['max_speed_m_s'],2.)
  for change in [dict(simulation_speed_limit_m_s=3.),dict(simulation_speed_limit_m_s=True),dict(simulation_speed_limit_m_s=2.3,timing_mode='dual_clock')]:
   with self.assertRaises(ValueError):validate(dict(cfg,**change))

if __name__=='__main__':unittest.main(verbosity=2)
