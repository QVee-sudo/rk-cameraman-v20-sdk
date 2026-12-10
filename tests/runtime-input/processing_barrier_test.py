"""Actual processing barrier with transport stubs: no ROS/model/physics runtime."""
import concurrent.futures,importlib.util,io,json,sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'src/adapters/ros2/unified_follow'))
from configuration import load_profile,validate
from execution_barrier import ExecutionBarrier
from processing_inputs import native_step_ready,result_ready,processed_input_ros
from startup_geometry import front_corner_values
spec=importlib.util.spec_from_file_location('navigation_qos',ROOT/'ros2/rk_cameraman_nav2/rk_cameraman_nav2/navigation_qos.py');qos=importlib.util.module_from_spec(spec);spec.loader.exec_module(qos)

class Processing(unittest.TestCase):
 def fixture(self,zero=False):
  b=object.__new__(ExecutionBarrier);b.guard_samples={};b.binding_samples={};b.log=io.StringIO();b.application={'input_processed_ros':'1000000000','state_ros':'1000000000','reference_id':'r'}
  b.guard={'decision_ros':'1000000000','received_reference_id':'r','pending_id':'r','active_id':'r','matched':'True','permit_sequence':'7','candidate_sequence':'5'}
  b.sensor={'depth_stamp_ns':'1000000000','obstacles_stamp_ns':'1000000000','sensor_tf_ready':'True'};b.nav_ns=1000000000;b.nav_reason='PLAN_ACCEPTED';b.binding={'decision':'QUALIFIED','request_id':'r','candidate_ros':'1000000000','candidate_sequence':'5'}
  permit={'issued_sim':1000000000,'accepted':True,'sequence':7,'id':'r','v':0. if zero else .1,'w':0.}
  bridge=N(sim=N(time_s=1.),navigation_depth_published_ns=1000000000,last_permission_received=permit)
  executor=N(spin_once=lambda **_:None);return b,bridge,executor
 def test_matching_transaction_and_legal_zero_complete(self):
  for zero in [False,True]:
   b,bridge,executor=self.fixture(zero);b.settle(bridge,executor,seconds=.2);row=json.loads(b.log.getvalue());self.assertTrue(row['commandCommitted']);self.assertEqual(row['newPhysics'],0)
 def test_mismatched_candidate_cannot_commit(self):
  b,bridge,executor=self.fixture();b.binding['candidate_sequence']='8'
  with patch('execution_barrier.time.monotonic',side_effect=[0,0,0,1]):
   with self.assertRaises(TimeoutError):b.settle(bridge,executor,seconds=.2)
  self.assertTrue(json.loads(b.log.getvalue())['failed'])
 def test_current_clock_with_old_state_does_not_count_as_processed(self):
  b,bridge,executor=self.fixture(True);b.application['state_ros']='983333333'
  with patch('execution_barrier.time.monotonic',side_effect=[0,0,0,1]):
   with self.assertRaises(TimeoutError):b.settle(bridge,executor,seconds=.2)
 def test_stop_does_not_wait_for_new_planning_from_stopped_application(self):
  b,bridge,executor=self.fixture(True);b.application={'terminal_stopped':'True','reference_action':'2','reference_id':'r'};b.guard['pending_id']='';b.settle(bridge,executor,seconds=.2)
  self.assertTrue(json.loads(b.log.getvalue())['zeroCommandAccepted'])
 def test_retransmission_preserves_actual_message_objects_and_clock(self):
  b,bridge,executor=self.fixture(True);b.application={};sent=[];depth1=object();depth2=object();tf=object();state=object();bridge.last_depth_messages=(depth1,depth2);bridge.last_base_tf=tf;bridge.last_state=state
  for n in ['clock_pub','state_pub','return_pub','obstacle_pub']:setattr(bridge,n,N(publish=lambda obj,n=n:sent.append((n,obj))))
  bridge.tf=N(sendTransform=lambda obj:sent.append(('tf',obj)))
  with patch.dict(sys.modules,{'rosgraph_msgs.msg':N(Clock=lambda **kw:N(**kw)),'wire':N(stamp=lambda n:n)}),patch('execution_barrier.time.monotonic',side_effect=[0,0,.2,.2,1]):
   with self.assertRaises(TimeoutError):b.settle(bridge,executor,seconds=.3)
  self.assertEqual(bridge.sim.time_s,1.);self.assertIn(('state_pub',state),sent);self.assertIn(('return_pub',depth1),sent);self.assertIn(('obstacle_pub',depth2),sent);self.assertIn(('tf',tf),sent);self.assertEqual(sent[0][1].clock,1000000000)
 def test_current_permit_selects_its_own_guard_receipt(self):
  b,bridge,executor=self.fixture();matching=dict(b.guard);b.guard={'decision_ros':'0','received_reference_id':'r'};b.guard_samples[7]=matching;b.settle(bridge,executor,seconds=.2);self.assertTrue(json.loads(b.log.getvalue())['commandCommitted'])
 def test_input_callbacks_cannot_double_planning_frequency(self):
  self.assertTrue(native_step_ready(1000000000,1000000000,60));self.assertFalse(native_step_ready(1008333333,1008333333,60));self.assertFalse(native_step_ready(1000000000,983333333,60));self.assertTrue(native_step_ready(1016666667,1016666667,60))
 def test_rgb_acknowledges_consumed_state_without_a_native_core_tick(self):
  self.assertEqual(processed_input_ros('rgb_2d',100,100,-1),100)
  self.assertEqual(processed_input_ros('rgb_2d',100,90,-1),90)
  self.assertEqual(processed_input_ros('rgb_2d',100,-1,-1),-1)
  self.assertEqual(processed_input_ros('native_depth',100,100,90),90)
 def test_future_result_waits_without_retagging_and_errors_are_consumed(self):
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow.yaml');f=concurrent.futures.Future();f.set_result({'source_sim':1000000000});self.assertFalse(result_ready(cfg,f,983333333));self.assertTrue(result_ready(cfg,f,1000000000));self.assertEqual(f.result()['source_sim'],1000000000)
  failed=concurrent.futures.Future();failed.set_exception(ValueError('model failed'));self.assertTrue(result_ready(cfg,failed,0));self.assertFalse(result_ready(cfg,concurrent.futures.Future(),0))
 def test_old_pointcloud_qos_remains_default(self):
  old=object();module=N(QoSProfile=lambda **v:v,ReliabilityPolicy=N(RELIABLE='reliable'),qos_profile_sensor_data=old)
  with patch.dict(sys.modules,{'rclpy.qos':module}):self.assertIs(qos.pointcloud_qos(),old);self.assertEqual(qos.pointcloud_qos(True),{'depth':4,'reliability':'reliable'})
  with self.assertRaises(ValueError):qos.pointcloud_qos('true')
 def test_lockstep_requires_both_ends_and_does_not_break_legacy_profile(self):
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow.yaml');self.assertTrue(cfg['lockstep_execution']);old=load_profile(ROOT/'config/follow_runtime/server_lockstep.yaml');self.assertFalse(old.get('navigation_reliable',False))
  for change in [dict(reference_handoff=False),dict(navigation_reliable=False),dict(timing_mode='dual_clock'),dict(lockstep_execution='true'),dict(planner_init_timeout_s=0),dict(render_far_m=float('inf'))]:
   with self.assertRaises(ValueError):validate(dict(cfg,**change))
 def test_startup_unknown_cells_are_not_filled(self):
  grid=N(info=N(origin=N(position=N(x=-1.,y=-1.)),resolution=.5,width=4,height=4),data=[-1]*16);od=N(x_m=0.,y_m=0.,yaw_rad=0.)
  self.assertEqual(front_corner_values(grid,od),[-1,-1]);self.assertEqual(grid.data,[-1]*16)

if __name__=='__main__':unittest.main(verbosity=2)
