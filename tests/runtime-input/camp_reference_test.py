"""Adapter publication-gap invariants. No SDK or model imports."""
import importlib.util,unittest
from pathlib import Path
p=Path(__file__).resolve().parents[2]/'src/adapters/mujoco/camp/reference_gate.py'
s=importlib.util.spec_from_file_location('p26_reference_gate',p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
class ReferenceGateTests(unittest.TestCase):
    def test_gap_retains_same_immutable_expiry(self):
        previous=dict(sequence=3,issuedAt=1.,validUntil=1.15)
        actual=m.effective_reference(dict(reference=None,state='WAIT_U0_PUBLICATION'),previous,1.05)
        self.assertIs(actual,previous);self.assertEqual(actual['validUntil'],1.15)
    def test_expiry_does_not_renew(self):
        self.assertIsNone(m.effective_reference(dict(reference=None,state='WAIT_U0_PUBLICATION'),dict(validUntil=1.15),1.15))
    def test_stop_or_missing_input_never_carries(self):
        for state in ['HOLD','WAIT_INPUT','WAIT_VALID_RESULT']:
            self.assertIsNone(m.effective_reference(dict(reference=None,state=state),dict(validUntil=10),2))
    def test_fresh_publication_is_not_rebuilt(self):
        new=dict(sequence=4,validUntil=2.15)
        self.assertIs(m.effective_reference(dict(reference=new,state='FOLLOW_REFERENCE'),dict(sequence=3,validUntil=2.1),2),new)
if __name__=='__main__':unittest.main()
