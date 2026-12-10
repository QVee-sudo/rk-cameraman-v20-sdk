import json,socket,sys,tempfile,threading,time,unittest
from unittest.mock import patch
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'src/adapters/ros2/unified_follow'))
from model_transport import request_model
from configuration import load_profile,validate

class Transport(unittest.TestCase):
 def exchange(self,delay,reply,timeout):
  with tempfile.TemporaryDirectory(prefix='mt') as directory:
   unix=hasattr(socket,'AF_UNIX');address=str(Path(directory)/'s') if unix else ('127.0.0.1',0);server=socket.socket(socket.AF_UNIX if unix else socket.AF_INET,socket.SOCK_STREAM);server.bind(address);address=address if unix else server.getsockname();server.listen(1);errors=[]
   def serve():
    try:
     with server.accept()[0] as c:
      row=json.loads(c.makefile('rb').readline());self.assertEqual(row,{'op':'frame'});time.sleep(delay)
      try:c.sendall(reply)
      except (BrokenPipeError,ConnectionResetError):pass
    except BaseException as e:errors.append(e)
    finally:server.close()
   thread=threading.Thread(target=serve);thread.start()
   try:
    # Windows Python lacks AF_UNIX: exercise identical stream I/O on loopback.
    # Linux runs this fixture with the actual Unix socket transport.
    with patch.object(socket,'AF_UNIX',socket.AF_UNIX if unix else socket.AF_INET,create=True):return request_model(address,{'op':'frame'},timeout)
   finally:
    thread.join(2);self.assertFalse(thread.is_alive());self.assertFalse(errors,errors)
 def test_slow_response_uses_explicit_communication_budget(self):
  self.assertEqual(self.exchange(.08,b'{"result":1}\n',.5),{'result':1})
 def test_timeout_remains_a_failure(self):
  with self.assertRaises(TimeoutError):self.exchange(.08,b'{"result":1}\n',.01)
 def test_partial_response_is_rejected(self):
  with self.assertRaisesRegex(RuntimeError,'MODEL_EOF'):self.exchange(0,b'{"result":1}',.5)
 def test_budget_is_bounded_and_does_not_change_ros_expiry(self):
  cfg=load_profile(ROOT/'config/follow_runtime/ros_time_follow_2m.yaml');self.assertEqual(cfg['model_request_timeout_s'],60.);self.assertEqual(cfg['observation_sim_ms'],300)
  for value in [0,61,float('nan'),True]:
   with self.assertRaises(ValueError):validate(dict(cfg,model_request_timeout_s=value))

if __name__=='__main__':unittest.main(verbosity=2)
