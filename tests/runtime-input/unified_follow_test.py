"""Boundaries that ROS transport alone cannot enforce."""
import copy,json,sys,unittest
from pathlib import Path
P=Path(__file__).resolve().parents[2];sys.path.insert(0,str(P/'src/adapters/ros2/unified_follow'))
from configuration import load_profile,config_id,validate
from policy import ReferenceAuthority,FinalGate,StopObserver,digest
class Contract(unittest.TestCase):
 def setUp(self):
  self.cfg=load_profile(P/'config/follow_runtime/server_lockstep.yaml','rgb_2d');self.ctx=dict(session='test',boot='b1',epoch=1,config=config_id(self.cfg));self.r=dict(context=self.ctx,id='b1/1',sequence=1,action=0,source_sim=1_000_000_000,issued_sim=1_000_000_000,expires_sim=1_300_000_000,source_wall=2_000_000_000,issued_wall=2_000_000_000,expires_wall=2_800_000_000,path=[[0.,0.,0.],[1.,0.,0.]],speed_limit=.2,has_gimbal=False,gimbal=[0.,0.],core=['test',1,1.],reason='fixture')
 def permit(self,r=None):
  r=r or self.r;return dict(context=self.ctx,sequence=1,reference=r,reference_hash=digest(r),issued_sim=1_000_000_000,expires_sim=1_150_000_000,issued_wall=2_000_000_000,expires_wall=2_150_000_000,v=.1,w=0.,reason='BOUND_NAVIGATION_COMMAND')
 def test_config_identity_and_invalid_lease(self):
  self.assertNotEqual(self.ctx['config'],config_id(load_profile(P/'config/follow_runtime/server_lockstep.yaml','native_depth')))
  for delta in [dict(execution_lease_ms=600),dict(guard_period_ms=150),dict(vision_delay_ms=10),dict(max_speed_m_s=1.3)]:
   with self.assertRaises(ValueError):validate(dict(self.cfg,**delta))
 def test_duplicate_cannot_renew_parent(self):
  a=ReferenceAuthority(self.ctx,self.cfg);self.assertEqual(a.receive(self.r,1_000_000_000,2_000_000_000),'ACCEPTED');self.assertEqual(a.receive(self.r,1_200_000_000,2_100_000_000),'DUPLICATE_NO_RENEWAL');self.assertIsNone(a.current(1_300_000_000,2_100_000_000))
 def test_config_and_epoch_rejected(self):
  for key,value in [('config','wrong'),('epoch',2),('boot','other')]:
   r=copy.deepcopy(self.r);r['context'][key]=value;self.assertTrue(ReferenceAuthority(self.ctx,self.cfg).receive(r,1_000_000_000,2_000_000_000).startswith('REJECTED'))
 def test_delayed_and_mutated_reference(self):
  a=ReferenceAuthority(self.ctx,self.cfg);a.receive(self.r,1_000_000_000,2_000_000_000);r=copy.deepcopy(self.r);r['path'][1][0]=2.;self.assertEqual(a.receive(r,1_000_000_000,2_000_000_000),'REJECTED_ID_MUTATION');self.assertIsNone(a.active)
  self.assertTrue(a.receive(self.r,1_300_000_000,2_000_000_000).startswith('REJECTED'))
 def test_execution_150_is_not_reference_600(self):
  g=FinalGate(self.ctx,self.cfg);self.assertTrue(g.receive(self.permit(),1_000_000_000,2_000_000_000));self.assertEqual(g.output(1_100_000_000,2_100_000_000)[0],.1);self.assertEqual(g.output(1_150_000_000,2_100_000_000)[:2],(0.,0.));self.assertIsNotNone(g.authority.current(1_150_000_000,2_100_000_000))
 def test_child_expiry_cannot_outlive_parent(self):
  for key,value in [('expires_sim',1_600_000_000),('expires_wall',2_600_000_000)]:
   p=self.permit();p[key]=value;self.assertFalse(FinalGate(self.ctx,self.cfg).receive(p,1_000_000_000,2_000_000_000))
 def test_wall_expiry_and_invalid_state(self):
  g=FinalGate(self.ctx,self.cfg);g.receive(self.permit(),1_000_000_000,2_000_000_000);self.assertEqual(g.output(1_010_000_000,2_150_000_000)[:2],(0.,0.));self.assertEqual(g.output(1_010_000_000,2_010_000_000,False)[:2],(0.,0.))
 def test_reset_and_terminal_stop_need_new_context(self):
  a=ReferenceAuthority(self.ctx,self.cfg);a.receive(self.r,1_000_000_000,2_000_000_000);a.current(0,2_000_000_000);self.assertTrue(a.stopped);r=copy.deepcopy(self.r);r.update(id='b1/2',sequence=2);self.assertEqual(a.receive(r,1_000_000_000,2_000_000_000),'REJECTED_NEW_CONTEXT_REQUIRED')
 def test_unknown_cannot_confirm_stopped(self):
  o=StopObserver(self.cfg);s=dict(seq=1,sim=0,wall=0,valid=True,v=0.,lateral=0.,yaw=0.);self.assertFalse(o.update(s,0,0));self.assertFalse(o.update(s,600_000_000,600_000_000));s.update(seq=2,sim=600_000_000,wall=600_000_000,valid=False);self.assertFalse(o.update(s,600_000_000,600_000_000))
if __name__=='__main__':unittest.main(verbosity=2)
