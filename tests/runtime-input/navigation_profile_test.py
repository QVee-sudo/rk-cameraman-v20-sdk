import sys,unittest
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src/adapters/ros2/unified_follow'),str(ROOT/'ros2/rk_cameraman_nav2')]
from configuration import load_profile,validate
from navigation_profile import parameters_for_profile

class Profile(unittest.TestCase):
 def setUp(self):self.base=yaml.safe_load((ROOT/'ros2/rk_cameraman_nav2/config/nav2_params.yaml').read_text());self.cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow.yaml')
 def test_original_low_speed_map_sensor_and_stop_defaults_remain(self):
  p,proof=parameters_for_profile(self.base,self.cfg);self.assertFalse(proof['explicitWideHorizon']);self.assertEqual(proof['depthRangeM'],2.5);self.assertEqual(p['local_costmap'],self.base['local_costmap']);self.assertEqual(p['collision_monitor'],self.base['collision_monitor'])
 def test_wide_profile_covers_original_rollout_and_expands_stop_envelope(self):
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow_2m.yaml');p,proof=parameters_for_profile(self.base,cfg);self.assertAlmostEqual(proof['forwardPruneM'],2.3*1.7);self.assertAlmostEqual(proof['frontStopM'],5.27);self.assertEqual(proof['stopHalfWidthM'],.6);self.assertTrue(proof['unknownSpacePreserved']);self.assertEqual(self.base['local_costmap']['local_costmap']['ros__parameters']['width'],4);self.assertEqual(p['local_costmap']['local_costmap']['ros__parameters']['width'],24)
 def test_partial_or_unbounded_configuration_is_rejected(self):
  for extra in [dict(navigation_depth_range_m=10),dict(navigation_depth_range_m=10,navigation_costmap_size_m=4),dict(navigation_depth_range_m=float('nan'),navigation_costmap_size_m=24),dict(navigation_depth_range_m=10,navigation_costmap_size_m=24)]:
   with self.assertRaises(ValueError):validate(dict(self.cfg,**extra))
 def test_insufficient_depth_does_not_shorten_stop_distance_to_pass(self):
  cfg=dict(self.cfg,simulation_speed_limit_m_s=2.3,max_speed_m_s=2.3,navigation_depth_range_m=3,navigation_costmap_size_m=8)
  with self.assertRaises(ValueError):parameters_for_profile(self.base,validate(cfg))
 def test_extended_stopping_observation_requires_explicit_simulation_bound(self):
  with self.assertRaises(ValueError):validate(dict(self.cfg,duration_sim_s=24.))
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow_2m.yaml');self.assertEqual(cfg['duration_sim_s'],24.)
  for extra in [dict(simulation_run_limit_s=31),dict(duration_sim_s=25),dict(stop_sim_s=24)]:
   with self.assertRaises(ValueError):validate(dict(cfg,**extra))
 def test_runtime_limit_is_separate_from_ros_duration_and_deadlines(self):
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow_2m.yaml');self.assertEqual(cfg['simulation_runtime_limit_s'],420.);self.assertEqual(cfg['duration_sim_s'],24.)
  for value in [0,481,float('nan'),True]:
   with self.assertRaises(ValueError):validate(dict(cfg,simulation_runtime_limit_s=value))

if __name__=='__main__':unittest.main(verbosity=2)
