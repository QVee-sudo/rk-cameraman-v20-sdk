"""Clock-domain contracts: pause, expiry, reset and legacy mode remain distinct."""
import copy,sys,unittest
from pathlib import Path
P=Path(__file__).resolve().parents[2];sys.path.insert(0,str(P/'src/adapters/ros2/unified_follow'))
from configuration import load_profile,config_id,validate
from policy import ReferenceAuthority,FinalGate,StopObserver,digest
from clock_policy import observation_fresh,business_timer

class ROSTime(unittest.TestCase):
 def setUp(self):
  self.cfg=load_profile(P/'config/follow_runtime/ros_time.yaml','native_depth');self.ctx=dict(session='clock-test',boot='b',epoch=1,config=config_id(self.cfg))
  self.r=dict(context=self.ctx,id='b/1',sequence=1,action=0,source_sim=1_000_000_000,issued_sim=1_000_000_000,expires_sim=1_150_000_000,source_wall=5_000_000_000,issued_wall=5_000_000_000,expires_wall=0,path=[[0.,0.,0.],[1.,0.,0.]],speed_limit=.2,has_gimbal=False,gimbal=[0.,0.],core=['clock-test',1,1.],reason='fixture')
 def permit(self):return dict(context=self.ctx,sequence=1,reference=self.r,reference_hash=digest(self.r),issued_sim=1_000_000_000,expires_sim=1_150_000_000,issued_wall=5_000_000_000,expires_wall=0,v=.1,w=0.,reason='BOUND_NAVIGATION_COMMAND')
 def test_runtime_pause_does_not_age_reference_or_permit(self):
  g=FinalGate(self.ctx,self.cfg);self.assertTrue(g.receive(self.permit(),1_000_000_000,5_000_000_000));self.assertEqual(g.output(1_000_000_000,900_000_000_000)[:2],(.1,0.))
 def test_ros_time_expiry_still_stops_at_exact_boundary(self):
  g=FinalGate(self.ctx,self.cfg);g.receive(self.permit(),1_000_000_000,5_000_000_000);self.assertEqual(g.output(1_149_999_999,900_000_000_000)[0],.1);self.assertEqual(g.output(1_150_000_000,5_000_000_000)[:2],(0.,0.))
 def test_child_cannot_extend_ros_time_parent(self):
  p=self.permit();p['expires_sim']+=1;self.assertFalse(FinalGate(self.ctx,self.cfg).receive(p,1_000_000_000,5_000_000_000))
 def test_duplicate_cannot_renew_reference(self):
  a=ReferenceAuthority(self.ctx,self.cfg);self.assertEqual(a.receive(self.r,1_000_000_000,5_000_000_000),'ACCEPTED');self.assertEqual(a.receive(self.r,1_100_000_000,900_000_000_000),'DUPLICATE_NO_RENEWAL');self.assertIsNone(a.current(1_150_000_000,900_000_000_000))
 def test_reset_requires_new_context(self):
  a=ReferenceAuthority(self.ctx,self.cfg);a.receive(self.r,1_000_000_000,5_000_000_000);a.current(0,6_000_000_000);r=copy.deepcopy(self.r);r.update(id='b/2',sequence=2);self.assertEqual(a.receive(r,1_000_000_000,7_000_000_000),'REJECTED_NEW_CONTEXT_REQUIRED')
 def test_stop_confirmation_uses_advancing_ros_time_samples(self):
  o=StopObserver(self.cfg);s=dict(seq=1,sim=0,wall=1,valid=True,v=0.,lateral=0.,yaw=0.);self.assertFalse(o.update(s,0,1));self.assertFalse(o.update(s,0,900_000_000_000));s.update(seq=2,sim=600_000_000);self.assertTrue(o.update(s,600_000_000,1))
 def test_mode_identity_and_legacy_fail_closed(self):
  legacy=load_profile(P/'config/follow_runtime/server_lockstep.yaml','native_depth');self.assertNotEqual(config_id(legacy),config_id(self.cfg));self.assertTrue(ReferenceAuthority(self.ctx,legacy).receive(self.r,1_000_000_000,5_000_000_000).startswith('REJECTED'))
  bad=dict(self.cfg,timing_mode='accidental');self.assertRaises(ValueError,validate,bad)
 def test_future_execution_permission_is_rejected(self):
  p=self.permit();p['issued_sim']+=1;self.assertFalse(FinalGate(self.ctx,self.cfg).receive(p,1_000_000_000,9_000_000_000))

 def test_observation_age_uses_selected_clock(self):
  self.assertTrue(observation_fresh(self.cfg,1_000_000_000,1_100_000_000,1,9_000_000_001))
  self.assertFalse(observation_fresh(self.cfg,1_000_000_000,1_300_000_001,1,2))
  self.assertFalse(observation_fresh(self.cfg,1_100_000_000,1_000_000_000,1,2))
  legacy=load_profile(P/'config/follow_runtime/server_lockstep.yaml','native_depth')
  self.assertFalse(observation_fresh(legacy,1_000_000_000,1_100_000_000,1,9_000_000_001))

 def test_business_timer_uses_node_ros_clock(self):
  from types import SimpleNamespace
  from unittest.mock import patch
  ros_clock=object();steady_clock=object();calls=[]
  node=SimpleNamespace(get_clock=lambda:ros_clock,create_timer=lambda period,callback,clock:calls.append(clock))
  module=SimpleNamespace(Clock=lambda clock_type:steady_clock,ClockType=SimpleNamespace(STEADY_TIME=1))
  with patch.dict(sys.modules,{'rclpy.clock':module}):
   business_timer(node,.01,lambda:None,self.cfg)
   legacy=load_profile(P/'config/follow_runtime/server_lockstep.yaml','native_depth')
   business_timer(node,.01,lambda:None,legacy)
  self.assertEqual(calls,[ros_clock,steady_clock])

if __name__=='__main__':unittest.main(verbosity=2)
