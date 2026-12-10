"""Startup state isolation and unchanged observation age boundaries (no models/ROS)."""
import sys, unittest
from pathlib import Path
from types import SimpleNamespace
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/adapters/vision/camp-ros'),str(ROOT/'src/adapters/ros2/unified_follow')]
from model_startup import warm_models
from inference_startup import require_ready
from vision_health import VisionHealth

class Calls:
    def __init__(self): self.counts={}; self.context={}
    def add(self,key): self.counts[key]=self.counts.get(key,0)+1
class Detector:
    def __init__(self,calls): self.calls=calls
    def process(self,rgb,frame): self.calls.add('detector'); return None
class Tracker:
    def __init__(self,calls,fail=False):
        self.calls=calls; self.initialized=set(); self.failed=set(); self.current=None; self.fail=fail
        self.tracker=SimpleNamespace(z_dict1={},z_dict_list=[],state=None,frame_id=0)
    def process(self,rgb,frame,selection):
        self.calls.add('backbone'); self.current=frame['streamId']; self.tracker.state=selection['initBoxPixels']
        if frame['frameIndex']==0:
            self.initialized.add(self.current); self.tracker.z_dict_list.append('template')
        else:
            self.calls.add('transformer'); self.tracker.frame_id+=1
            if self.fail: raise RuntimeError('forward failed')

class ReadinessTests(unittest.TestCase):
    def run_warmup(self,second_ms=50,fail=False):
        c=Calls(); s=Tracker(c,fail); charges=[]
        # Cold first cycle may exceed budget. Readiness requires the second cycle.
        stamps=iter([0,0,12_000_000_000,12_000_000_000,12_000_000_000+int(second_ms*1e6),13_000_000_000])
        kwargs=dict(clock=lambda:next(stamps),before_detector=lambda:charges.append('D'),before_tracker=lambda:charges.append('T'))
        frame=dict(runId='test',width=1280,height=720,imageSha256='abc')
        return c,s,charges,lambda:warm_models(Detector(c),s,SimpleNamespace(shape=(720,1280,3)),frame,c,**kwargs)
    def assert_reset(self,s):
        self.assertEqual(s.initialized,set()); self.assertEqual(s.failed,set()); self.assertIsNone(s.current)
        self.assertIsNone(s.tracker.state); self.assertEqual(s.tracker.z_dict_list,[]); self.assertEqual(s.tracker.frame_id,0)
    def test_counts_and_no_track_state_escape(self):
        c,s,charges,run=self.run_warmup(); report=run()
        self.assertTrue(report['inferenceReady']); self.assertEqual(report['nnForwards'],8)
        self.assertEqual(c.counts,dict(detector=2,backbone=4,transformer=2))
        self.assertEqual(charges,['D','T','T','D','T','T']); self.assertEqual(c.context,{})
        self.assertEqual(report['controlObservations'],0); self.assert_reset(s)
        self.assertEqual(require_ready(dict(readiness=report)),report)
    def test_slow_second_cycle_does_not_authorize_control(self):
        c,s,_,run=self.run_warmup(801); report=run(); self.assertFalse(report['inferenceReady']); self.assert_reset(s)
        with self.assertRaises(RuntimeError):require_ready(dict(readiness=report))
    def test_failure_resets_partial_initialization(self):
        c,s,_,run=self.run_warmup(fail=True)
        with self.assertRaisesRegex(RuntimeError,'forward failed'):run()
        self.assert_reset(s); self.assertEqual(c.context,{})
    def test_loaded_is_not_ready_and_invalid_proof_is_rejected(self):
        for report in [dict(state='MODEL_LOADED'),dict(inferenceReady=True,trackingStateReset=False,checkCycleMs=1),dict(inferenceReady=True,trackingStateReset=True,checkCycleMs=float('nan'))]:
            with self.subTest(report=report),self.assertRaises(RuntimeError):require_ready(dict(readiness=report))
    def test_ros_time_keeps_wall_slow_result_diagnostic_only(self):
        h=VisionHealth(300,800,ros_time=True);r=h.observe(0,0,0,25_000_000_000)
        self.assertTrue(r['fresh']);self.assertTrue(r['runtimeBudgetExceeded']);self.assertFalse(r['warn'])
        self.assertFalse(h.observe(0,301_000_000,0,25_000_000_000)['fresh'])
    def test_no_budget_extension(self):
        c=Calls(); s=Tracker(c)
        with self.assertRaises(ValueError):warm_models(Detector(c),s,SimpleNamespace(shape=(720,1280,3)),dict(width=1280,height=720),c,budget_ms=801)
    def test_age_boundaries_and_first_result_summary(self):
        for sim,wall,valid in [(400,800,True),(401,20,False),(20,801,False),(-1,0,False),(0,-1,False)]:
            h=VisionHealth(400,800); result=h.observe(0,int(sim*1e6),0,int(wall*1e6))
            self.assertEqual(result['fresh'],valid); self.assertEqual(h.summary()['firstResultWithinBudget'],valid)
    def test_stale_warnings_and_recovery_preserve_original_age(self):
        h=VisionHealth(400,800)
        self.assertEqual([h.observe(0,0,0,900_000_000)['warn'] for _ in range(4)],[True,False,True,False])
        fresh=h.observe(1_000_000_000,1_000_000_000,1_000_000_000,1_010_000_000)
        self.assertTrue(fresh['fresh']); self.assertEqual(h.summary()['staleFrames'],4); self.assertEqual(h.consecutive,0)
if __name__=='__main__':unittest.main(verbosity=2)
