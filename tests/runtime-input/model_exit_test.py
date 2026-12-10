"""Exercise real child-process return and output preservation without a model."""
import json,subprocess,sys,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];worker=ROOT/'src/adapters/vision/camp-ros/worker.py'

class Exit(unittest.TestCase):
 def execute(self,source):
  with tempfile.TemporaryDirectory() as name:
   b=Path(name);provider=b/'provider.py';provider.write_text(source)
   command=[sys.executable,'-B','-c',"import importlib.util,sys;from pathlib import Path;s=importlib.util.spec_from_file_location('worker',sys.argv[1]);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);m.run_provider(Path(sys.argv[2]),['--out',sys.argv[3]])",str(worker),str(provider),str(b)]
   p=subprocess.run(command,capture_output=True,text=True,timeout=5);receipt=json.loads((b/'WORKER-EXIT.json').read_text());return p,receipt
 def test_success_preserves_protocol_and_natural_exit(self):
  p,r=self.execute("import json,sys\n_STATE={'calls':object()}\nprint(json.dumps({'op':'ready'}),flush=True)\nprint(json.dumps({'op':'close','complete':True}),flush=True)\n")
  self.assertEqual(p.returncode,0,p.stderr);self.assertEqual([json.loads(x)['op'] for x in p.stdout.splitlines()],['ready','close']);self.assertTrue(r['referenceCleanupCompleted']);self.assertFalse(r['forcedExit'])
 def test_failure_is_not_converted_to_success(self):
  p,r=self.execute("_STATE={}\nraise RuntimeError('provider failed')\n")
  self.assertNotEqual(p.returncode,0);self.assertFalse(r['providerReturned']);self.assertIn('provider failed',p.stderr)
 def test_model_reference_released_before_child_exit(self):
  source="import sys\nclass Calls:\n def __del__(self):print('RELEASED',flush=True)\n_STATE={'calls':Calls()}\nprint('PROVIDER_RETURN',flush=True)\n"
  p,r=self.execute(source);self.assertEqual(p.returncode,0,p.stderr);self.assertEqual(p.stdout.splitlines(),['PROVIDER_RETURN','RELEASED']);self.assertTrue(r['providerReturned'])

if __name__=='__main__':unittest.main(verbosity=2)
