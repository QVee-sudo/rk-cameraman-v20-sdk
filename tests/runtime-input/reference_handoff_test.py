"""Reference receipt, execution commitment and withdrawal are different events."""
import ast,copy,sys,unittest
from types import SimpleNamespace
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'src/adapters/ros2/unified_follow'))
from configuration import load_profile,validate,config_id
from handoff import HandoffAuthority,candidate_decision
from policy import ReferenceAuthority
from native_path import native_forecast_path

class Handoff(unittest.TestCase):
 def setUp(self):
  self.cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow.yaml','native_depth');self.ctx=dict(session='handoff',boot='b',epoch=1,config=config_id(self.cfg));self.a=HandoffAuthority(self.ctx,self.cfg)
 def ref(self,seq,issued,expires,action=0):return dict(context=self.ctx,id='b/'+str(seq),sequence=seq,action=action,source_sim=issued,issued_sim=issued,expires_sim=expires,source_wall=1,issued_wall=1,expires_wall=0,path=[[0.,0.,0.],[1.,0.,0.]],speed_limit=.2,has_gimbal=False,gimbal=[0.,0.],core=['handoff',seq,issued/1e9],reason='fixture')
 def test_new_offer_does_not_replace_active_until_bound(self):
  a=self.ref(1,1000000000,1150000000);b=self.ref(2,1050000000,1200000000)
  self.a.receive(a,1000000000,0);self.assertTrue(self.a.bind(a['id'],a['issued_sim'],1000000000,0));self.a.receive(b,1050000000,0)
  self.assertEqual(self.a.current(1070000000,0)['id'],a['id']);self.assertEqual(self.a.pending['id'],b['id']);self.assertTrue(self.a.bind(b['id'],b['issued_sim'],1080000000,0));self.assertEqual(self.a.current(1080000000,0)['id'],b['id'])
 def test_old_expiry_is_not_extended_while_new_offer_waits(self):
  a=self.ref(1,1000000000,1150000000);self.a.receive(a,1000000000,0);self.a.bind(a['id'],a['issued_sim'],1000000000,0);self.a.receive(self.ref(2,1050000000,1200000000),1050000000,0)
  self.assertIsNone(self.a.current(1150000000,0));self.assertEqual(a['expires_sim'],1150000000)
 def test_stop_clears_pending_and_prevents_late_commit(self):
  a=self.ref(1,1000000000,1150000000);self.a.receive(a,1000000000,0);self.a.receive(self.ref(2,1010000000,1160000000,2),1010000000,0)
  self.assertIsNone(self.a.current(1010000000,0));self.assertFalse(self.a.bind(a['id'],a['issued_sim'],1020000000,0));self.assertEqual(self.a.receive(self.ref(3,1020000000,1170000000),1020000000,0),'REJECTED_NEW_CONTEXT_REQUIRED')
 def test_bad_stamp_unknown_id_and_stale_commit_rejected(self):
  a=self.ref(1,1000000000,1150000000);self.a.receive(a,1000000000,0)
  for rid,stamp,now in [('missing',1000000000,1000000000),(a['id'],999999999,1000000000),(a['id'],1000000000,1150000000)]:self.assertFalse(self.a.bind(rid,stamp,now,0))
 def test_clock_rewind_clears_execution(self):
  a=self.ref(1,1000000000,1150000000);self.a.receive(a,1000000000,0);self.a.bind(a['id'],a['issued_sim'],1000000000,0);self.assertIsNone(self.a.current(0,0));self.assertFalse(self.a.bind(a['id'],a['issued_sim'],1000000000,0))
 def test_legacy_mode_is_not_forced_to_use_handoff(self):
  legacy=load_profile(ROOT/'config/follow_runtime/server_lockstep.yaml','native_depth');self.assertFalse(legacy.get('reference_handoff',False));self.assertIsInstance(ReferenceAuthority(self.ctx,legacy),ReferenceAuthority)
  tree=ast.parse((ROOT/'src/adapters/ros2/unified_follow/guard.py').read_text())
  assignment=next(n for n in ast.walk(tree) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Attribute) and t.attr=='authority' for t in n.targets))
  code=compile(ast.Expression(assignment.value),'actual-guard-authority-selector','eval')
  for cfg,expected in [(legacy,ReferenceAuthority),(self.cfg,HandoffAuthority)]:
   chosen=eval(code,{'self':SimpleNamespace(cfg=cfg,ctx=self.ctx),'ReferenceAuthority':ReferenceAuthority,'HandoffAuthority':HandoffAuthority})
   self.assertIsInstance(chosen,expected)
  with self.assertRaises(ValueError):validate(dict(legacy,reference_handoff=True))
  with self.assertRaises(ValueError):validate(dict(self.cfg,reference_handoff='true'))
 def test_zero_and_unsafe_candidates_withdraw_without_waiting(self):
  args=dict(controller_active=True,reference_active=True,qualified_order=False,output=(.1,0.),filtered=(.1,0.),safety_state='READY')
  self.assertEqual(candidate_decision(**args),'WAIT');self.assertEqual(candidate_decision(**dict(args,filtered=(0.,0.))),'WITHDRAW');self.assertEqual(candidate_decision(**dict(args,safety_state='DEPTH_STALE')),'WITHDRAW');self.assertEqual(candidate_decision(**dict(args,qualified_order=True)),'QUALIFIED')
 def test_path_preserves_control_and_forecast_endpoints(self):
  ref={'control':{'position':dict(x=-22.,y=1.,z=12.)},'forecast':{'duration':.5,'samples':[{'offset':.5,'position':dict(x=-22.,y=1.,z=14.)}]}}
  points=native_forecast_path(ref,dict(x=10.,y=20.),dict(x=-20.,z=10.));self.assertEqual(points[0][:2],(10.,20.));self.assertEqual(points[-1][:2],(14.,22.));self.assertIn((12.,22.),[p[:2] for p in points]);self.assertLessEqual(len(points),256)
  bad=copy.deepcopy(ref);bad['forecast']['samples'][0]['offset']=.6
  with self.assertRaises(ValueError):native_forecast_path(bad,dict(x=10.,y=20.),dict(x=-20.,z=10.))

if __name__=='__main__':unittest.main(verbosity=2)
