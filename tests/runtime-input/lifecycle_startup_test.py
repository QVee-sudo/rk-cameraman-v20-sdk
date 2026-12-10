"""Lifecycle transport failures must reconcile real state without blind retries."""
import concurrent.futures,sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/adapters/ros2/unified_follow'))
from lifecycle_startup import LifecycleStartup
GET=N(Request=lambda:N());CHANGE=N(Request=lambda:N(transition=N(id=0)))

class Node:
 def __init__(self):self.states={'collision':1,'controller':1};self.sent=[];self.drop=False;self.deny=False;self.unknown=False;self.closed=[]
 def create_client(self,kind,path):
  name=path.split('/')[1]
  def send(request):
   f=concurrent.futures.Future();self.sent.append((name,kind,request))
   if kind is GET:f.set_result(N(current_state=N(id=99 if self.unknown else self.states[name])))
   else:
    if not self.deny:self.states[name]={1:2,3:3}[request.transition.id]
    if not self.drop:f.set_result(N(success=not self.deny))
   return f
  return N(service_is_ready=lambda:True,call_async=send)
 def destroy_client(self,c):self.closed.append(c)

class Startup(unittest.TestCase):
 def driver(self,node):return LifecycleStartup(node,['collision','controller'],lambda r:None,get_type=GET,change_type=CHANGE,timeout=1)
 def test_configure_then_activate_verified_by_get_state(self):
  n=Node();d=self.driver(n)
  for i in range(30):d.tick(i*.05)
  self.assertTrue(d.active);self.assertEqual(d.states,{'collision':3,'controller':3});self.assertEqual([r.transition.id for _,k,r in n.sent if k is CHANGE],[1,1,3,3]);d.close(n);self.assertEqual(len(n.closed),4)
 def test_lost_change_reply_is_reconciled_not_reapplied(self):
  n=Node();n.drop=True;d=self.driver(n)
  for i in range(120):d.tick(i*.2)
  self.assertTrue(d.active);self.assertEqual(len([r for _,k,r in n.sent if k is CHANGE]),4)
 def test_false_transition_reply_never_marks_node_active(self):
  n=Node();n.deny=True;d=self.driver(n)
  with self.assertRaises(TimeoutError):
   for i in range(30):d.tick(i*.05)
  self.assertFalse(d.active);self.assertEqual(n.states['collision'],1)
 def test_unexpected_state_fails_closed(self):
  n=Node();n.unknown=True;d=self.driver(n);d.tick(0)
  with self.assertRaises(RuntimeError):d.tick(.1)
  self.assertFalse(d.active)
 def test_already_active_nodes_need_no_transition(self):
  n=Node();n.states={k:3 for k in n.states};d=self.driver(n)
  for i in range(12):d.tick(i*.05)
  self.assertTrue(d.active);self.assertFalse(any(k is CHANGE for _,k,_ in n.sent))
 def test_transition_in_progress_is_not_retried_blindly_or_marked_ready(self):
  n=Node();n.states['collision']=10;d=self.driver(n)
  for i in range(10):d.tick(i*.05)
  self.assertFalse(d.active);self.assertFalse(any(k is CHANGE for _,k,_ in n.sent))
  n.states['collision']=2
  for i in range(10,40):d.tick(i*.05)
  self.assertTrue(d.active)
 def test_in_progress_transition_has_a_steady_timeout(self):
  n=Node();n.states['collision']=13;d=self.driver(n)
  with self.assertRaises(TimeoutError):
   for i in range(40):d.tick(i*.2)
  self.assertFalse(d.active)

if __name__=='__main__':unittest.main(verbosity=2)
