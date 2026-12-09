"""Finite server-PC camp integration. Run in an owned bounded systemd user unit."""
import argparse,json,os,shutil,signal,socket,subprocess,sys,time
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--work',type=Path,required=True);p.add_argument('--runtime',type=Path,required=True)
    p.add_argument('--sdk',type=Path,help='SDK checkout root; default is this repository')
    p.add_argument('--run',required=True);p.add_argument('--scenario',choices=['normal','vision-outage'],default='normal')
    a=p.parse_args();repo=Path(__file__).resolve().parents[2];work=a.work.resolve()
    if not a.run.replace('-','').isalnum():p.error('Use a fresh alphanumeric run name')
    if not a.runtime.is_file():p.error('Existing model runtime configuration required')
    node=os.environ.get('CAMERAMAN_NODE') or shutil.which('node')
    if not node:p.error('Node 22+ is required; nothing is installed automatically')
    work.mkdir(parents=True,exist_ok=True);(work/'runs').mkdir(exist_ok=True);(work/'models').mkdir(exist_ok=True)
    out=work/'runs'/a.run;model_out=work/'models'/a.run;sock=work/'model.sock'
    if out.exists() or model_out.exists() or sock.exists():raise FileExistsError('Fresh run/output/socket required')
    if len(str(sock).encode())>100:raise ValueError('Use a shorter private work path for Unix socket')
    env=dict(os.environ,CAMERAMAN_NODE=node,CAMERAMAN_MODEL_SOCKET=str(sock),MUJOCO_GL='osmesa',ROS_LOCALHOST_ONLY='1')
    env.setdefault('ROS_DOMAIN_ID','183');env['PYTHONDONTWRITEBYTECODE']='1'
    base=repo/'src/adapters/mujoco/camp';relay=None;app=None;receipts={}
    try:
        relay=subprocess.Popen([sys.executable,'-B',str(base/'model_relay.py'),'--payload',str(repo),'--work',str(work),'--out',str(model_out),'--runtime',str(a.runtime.resolve())],env=env)
        end=time.monotonic()+110
        while not sock.exists():
            if relay.poll() is not None:raise RuntimeError('Model load failed; inspect model output')
            if time.monotonic()>end:raise TimeoutError('Model startup')
            time.sleep(.1)
        app=subprocess.Popen([sys.executable,'-B',str(base/'integration_run.py'),'--payload',str(repo),'--sdk',str((a.sdk or repo).resolve()),'--out',str(out),'--scenario',a.scenario],env=env)
        receipts['applicationExit']=app.wait(timeout=210)
    finally:
        if app is not None and app.poll() is None:
            app.send_signal(signal.SIGINT)
            try:app.wait(timeout=15)
            except subprocess.TimeoutExpired:app.kill();app.wait(timeout=3)
        if sock.exists():
            connection=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);connection.settimeout(10)
            try:connection.connect(str(sock));connection.sendall(b'{"op":"close"}\n');connection.recv(4096)
            finally:connection.close()
        if relay is not None:
            try:receipts['modelExit']=relay.wait(timeout=20)
            except subprocess.TimeoutExpired:relay.send_signal(signal.SIGINT);relay.wait(timeout=10)
        receipts.update(run=a.run,scenario=a.scenario,appGone=app is None or app.poll() is not None,relayGone=relay is None or relay.poll() is not None)
        (work/(a.run+'-process.json')).write_text(json.dumps(receipts,indent=2))
    return 0 if receipts.get('applicationExit')==0 and receipts.get('modelExit')==0 else 2

if __name__=='__main__':raise SystemExit(main())
