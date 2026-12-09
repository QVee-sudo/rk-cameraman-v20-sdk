import copy,importlib.util,unittest
from pathlib import Path
p=Path(__file__).resolve().parents[2]/'src/interfaces/motion-lease/contract.py'
s=importlib.util.spec_from_file_location('lease_contract',p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
CTX=dict(sessionId='unit',epoch=1,bootId='boot-a')
def request(seq=1,sim=1_000_000_000,mono=10_000_000_000):
    ref=dict(sessionId='core',sequence=seq,issuedAt=sim/1e9,sourceTime=sim/1e9,validUntil=(sim+150_000_000)/1e9)
    return m.make_request(CTX,seq,ref,[[0.,0.,0.],[1.,0.,0.]],sim,mono)
def permit(req,seq=1):return dict(schema='cameraman.motion-permit/1',context=CTX,commandSeq=seq,lease=req,leaseSHA=m.digest(req),v=.12,w=0.,reason='test',revokeRequest=None)
class LeaseTests(unittest.TestCase):
    def test_original_deadlines_both_enforced(self):
        for sim,wall in [(1_150_000_000,10_010_000_000),(1_010_000_000,10_150_000_000)]:
            a=m.LeaseAuthority(CTX);a.receive(request(),1_000_000_000,10_000_000_000);self.assertIsNone(a.current(sim,wall))
    def test_duplicate_does_not_reactivate_or_renew(self):
        a=m.LeaseAuthority(CTX);r=request();a.receive(r,1_000_000_000,10_000_000_000);a.current(1_200_000_000,10_200_000_000)
        self.assertEqual(a.receive(r,1_200_000_000,10_200_000_000)['status'],'DUPLICATE');self.assertIsNone(a.active)
    def test_delayed_receipt_cannot_retime(self):
        a=m.LeaseAuthority(CTX);self.assertEqual(a.receive(request(),1_020_000_000,10_200_000_000)['reason'],'EXPIRED_OR_FUTURE')
    def test_old_sequence_after_new_rejected(self):
        a=m.LeaseAuthority(CTX);a.receive(request(2,1_020_000_000),1_020_000_000,10_000_000_000)
        self.assertEqual(a.receive(request(),1_020_000_000,10_000_000_000)['reason'],'OLD_SEQUENCE')
    def test_mutated_id_revokes(self):
        a=m.LeaseAuthority(CTX);r=request();a.receive(r,1_000_000_000,10_000_000_000);r['path'][1][0]=2.
        self.assertEqual(a.receive(r,1_000_000_000,10_000_000_000)['reason'],'ID_MUTATION');self.assertIsNone(a.active)
    def test_reset_rejects_old_boot_and_epoch(self):
        a=m.LeaseAuthority(CTX);a.reset(dict(sessionId='unit',epoch=2,bootId='boot-b'))
        self.assertEqual(a.receive(request(),1_000_000_000,10_000_000_000)['reason'],'CONTEXT_MISMATCH')
    def test_clock_rewind_latches(self):
        a=m.LeaseAuthority(CTX);a.receive(request(),1_000_000_000,10_000_000_000);a.current(0,10_010_000_000)
        self.assertTrue(a.clock_fault);self.assertIsNone(a.active);self.assertTrue(a.stopped)
    def test_final_gate_stops_when_guard_disappears(self):
        g=m.CommandGate(CTX);self.assertTrue(g.receive(permit(request()),1_000_000_000,10_000_000_000));self.assertEqual(g.output(1_010_000_000,10_010_000_000),(.12,0.))
        self.assertEqual(g.output(1_010_000_000,10_150_000_000),(0.,0.))
    def test_final_gate_rejects_duplicate_mutation_and_limits(self):
        g=m.CommandGate(CTX);bad=permit(request());bad['v']=1.;self.assertFalse(g.receive(bad,1_000_000_000,10_000_000_000))
        self.assertTrue(g.receive(permit(request()),1_000_000_000,10_000_000_000));self.assertFalse(g.receive(permit(request()),1_000_000_000,10_000_000_000))
    def test_invalid_state_never_reports_stopped(self):
        o=m.StopObserver()
        for i in range(100):self.assertFalse(o.update(dict(valid=False,seq=i,simNs=i*10_000_000,monoNs=i*10_000_000,v=0,lateralV=0,yawRate=0),i*10_000_000,i*10_000_000))
    def test_stop_window_needs_fresh_distinct_samples_and_both_clocks(self):
        o=m.StopObserver();result=False
        for i in range(51):
            state=dict(valid=True,seq=i,simNs=i*10_000_000,monoNs=i*10_000_000,v=0.,lateralV=0.,yawRate=0.)
            result=o.update(state,state['simNs'],state['monoNs'])
        self.assertTrue(result);self.assertFalse(o.update(state,1_500_000_000,1_500_000_000));self.assertIsNone(o.start_sim)
    def test_unknown_breaks_quiet_window(self):
        o=m.StopObserver()
        for i in range(45):o.update(dict(valid=True,seq=i,simNs=i*10_000_000,monoNs=i*10_000_000,v=0,lateralV=0,yawRate=0),i*10_000_000,i*10_000_000)
        o.update(dict(valid=False,seq=45,simNs=450_000_000,monoNs=450_000_000),450_000_000,450_000_000);self.assertIsNone(o.start_sim)
    def test_waiting_zero_is_not_revocation_and_never_renews(self):
        g=m.CommandGate(CTX);r=request();zero=permit(r);zero.update(v=0.,reason='WAITING_NAVIGATION')
        self.assertTrue(g.receive(zero,1_000_000_000,10_000_000_000));self.assertEqual(g.output(1_010_000_000,10_010_000_000),(0.,0.))
        self.assertTrue(g.receive(permit(r,2),1_020_000_000,10_020_000_000));self.assertEqual(g.output(1_030_000_000,10_030_000_000),(.12,0.))
        self.assertEqual(g.output(1_030_000_000,10_150_000_000),(0.,0.))
    def test_revoke_allows_new_fresh_request_but_stop_latches(self):
        a=m.LeaseAuthority(CTX);r=request();r.update(action='REVOKE',path=[])
        self.assertEqual(a.receive(r,1_000_000_000,10_000_000_000)['status'],'REVOKED');self.assertFalse(a.stopped)
        self.assertEqual(a.receive(request(2,1_010_000_000,10_010_000_000),1_010_000_000,10_010_000_000)['status'],'ACCEPTED')
    def test_stop_same_sampling_time_has_priority_over_follow(self):
        a=m.LeaseAuthority(CTX);a.receive(request(),1_000_000_000,10_000_000_000)
        stop=request(2);stop.update(action='STOP',path=[])
        self.assertEqual(a.receive(stop,1_000_000_000,10_010_000_000)['status'],'REVOKED');self.assertTrue(a.stopped);self.assertIsNone(a.active)
        self.assertEqual(a.receive(request(3,1_010_000_000),1_010_000_000,10_020_000_000)['reason'],'NEW_CONTEXT_REQUIRED')
    def test_stopped_becomes_unknown_when_sim_state_stale_even_if_wall_fresh(self):
        o=m.StopObserver()
        for i in range(51):
            state=dict(valid=True,seq=i,simNs=i*10_000_000,monoNs=i*10_000_000,v=0.,lateralV=0.,yawRate=0.)
            value=o.update(state,state['simNs'],state['monoNs'])
        self.assertTrue(value);self.assertFalse(o.update(state,650_000_000,550_000_000))
if __name__=='__main__':unittest.main()
