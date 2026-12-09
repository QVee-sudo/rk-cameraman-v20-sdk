"""Finite server-PC launcher. Run inside an owned bounded systemd user unit."""
import argparse,json,os,shutil,signal,socket,subprocess,sys,time
from pathlib import Path
def main():
 p=argparse.ArgumentParser();p.add_argument('--work',type=Path,required=True);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--sdk',type=Path);p.add_argument('--run',required=True);p.add_argument('--scenario',choices=['normal','app-crash','guard-crash'],default='normal');a=p.parse_args()
 repo=Path(__file__).resolve().parents[2];work=a.work.resolve();node=os.environ.get('CAMERAMAN_NODE') or shutil.which('node')
 if not a.run.replace('-','').isalnum() or not a.runtime.is_file() or not node:p.error('Fresh simple run ID, existing runtime and Node22+ required')
 work.mkdir(parents=True,exist_ok=True);(work/'runs').mkdir(exist_ok=True);(work/'models').mkdir(exist_ok=True);sock=work/'model.sock';out=work/'runs'/a.run;model_out=work/'models'/a.run
 if out.exists() or model_out.exists() or sock.exists():raise FileExistsError('Fresh output/socket required')
 if len(str(sock).encode())>100:raise ValueError('Short private work path required')
 env=dict(os.environ,CAMERAMAN_NODE=node,CAMERAMAN_MODEL_SOCKET=str(sock),MUJOCO_GL='osmesa',ROS_LOCALHOST_ONLY='1',PYTHONDONTWRITEBYTECODE='1');env.setdefault('ROS_DOMAIN_ID','187')
 base=repo/'src/adapters/mujoco/camp_control';relay=app=None;receipt={}
 try:
  relay=subprocess.Popen([sys.executable,'-B',str(base/'model_relay.py'),'--payload',str(repo),'--work',str(work),'--out',str(model_out),'--runtime',str(a.runtime.resolve())],env=env)
  until=time.monotonic()+110
  while not sock.exists():
   if relay.poll() is not None:raise RuntimeError('Model startup failed')
   if time.monotonic()>until:raise TimeoutError('Model startup')
   time.sleep(.1)
  app=subprocess.Popen([sys.executable,'-B',str(base/'integration_run.py'),'--sdk',str((a.sdk or repo).resolve()),'--out',str(out),'--scenario',a.scenario],env=env)
  receipt['applicationExit']=app.wait(timeout=230)
 finally:
  if app is not None and app.poll() is None:
   app.send_signal(signal.SIGINT)
   try:app.wait(timeout=15)
   except subprocess.TimeoutExpired:app.kill();app.wait(timeout=3)
  if sock.exists():
   c=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);c.settimeout(10)
   try:c.connect(str(sock));c.sendall(b'{"op":"close"}\n');c.recv(4096)
   finally:c.close()
  if relay is not None:
   try:receipt['modelExit']=relay.wait(timeout=20)
   except subprocess.TimeoutExpired:relay.send_signal(signal.SIGINT);relay.wait(timeout=10)
  receipt.update(run=a.run,scenario=a.scenario,appGone=app is None or app.poll() is not None,relayGone=relay is None or relay.poll() is not None)
  (work/(a.run+'-process.json')).write_text(json.dumps(receipt,indent=2))
 return 0 if receipt.get('applicationExit')==0 and receipt.get('modelExit')==0 else 2
if __name__=='__main__':raise SystemExit(main())
