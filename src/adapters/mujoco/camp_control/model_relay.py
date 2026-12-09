"""Host-only relay to the unchanged GPU provider; receives public RGB metadata only."""
import argparse
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import time


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--payload',type=Path,required=True)
    p.add_argument('--work',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--runtime',type=Path,help='Existing model environment config; no automatic installation')
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    runtime=json.loads((a.runtime or a.payload/'vision/MODEL-RUNTIME.json').read_text())
    frozen=a.payload/'src/adapters/vision/camp-ros/frozen'
    env=dict(os.environ)
    env.update(runtime['originalFullEnvironment'])
    env.update(PYTHONDONTWRITEBYTECODE='1',CUDA_VISIBLE_DEVICES=runtime.get('cudaVisibleDevices','GPU-c2c3a9bc-87fe-4339-4849-39c8b4f5910e'),CUDA_DEVICE_ORDER='PCI_BUS_ID')
    command=[runtime['python'],'-B',str(a.payload/'src/adapters/vision/camp-ros/provider.py'),
      '--frozen-dir',str(frozen),'--stark-source',runtime['starkSource'],
      '--model-ready',str(frozen/'MODEL-READY.json'),'--config',str(frozen/'config.json'),
      '--yolo-weights',runtime['yoloWeights'],'--stark-weights',runtime['starkWeights'],
      '--image-root',str(a.work/'runs'),'--out',str(a.out/'provider'),
      '--max-detector','8','--max-stark','130','--max-forwards','300']
    sockpath=Path(os.environ.get('CAMERAMAN_MODEL_SOCKET',str(a.work/'model.sock')))
    if sockpath.exists():raise FileExistsError(sockpath)
    started=time.monotonic()
    logs=(a.out/'provider.stderr').open('xb')
    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=logs,env=env,start_new_session=True)
    def request(row,seconds=30):
        process.stdin.write((json.dumps(row)+'\n').encode());process.stdin.flush()
        if not select.select([process.stdout],[],[],seconds)[0]:raise TimeoutError('Bounded model response')
        line=process.stdout.readline(1024*1024)
        if not line or not line.endswith(b'\n'):raise RuntimeError('Model EOF or oversized reply')
        return json.loads(line)
    listener=None
    replies=0
    normal=False
    try:
        if not select.select([process.stdout],[],[],100)[0]:raise TimeoutError('Model load deadline')
        ready=json.loads(process.stdout.readline(65536))
        if ready.get('op')!='ready':raise RuntimeError(ready)
        (a.out/'READY.json').write_text(json.dumps(ready))
        listener=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        listener.bind(str(sockpath));os.chmod(sockpath,0o600);listener.listen(1);listener.settimeout(2)
        while time.monotonic()-started<600:
            try:connection,_=listener.accept()
            except socket.timeout:continue
            with connection:
                connection.settimeout(35)
                incoming=connection.makefile('rb')
                raw=incoming.readline(65536)
                if not raw.endswith(b'\n'):raise ValueError('Bounded relay input')
                row=json.loads(raw)
                if row.get('op') not in ('frame','reset','close'):raise ValueError('Public model operation only')
                reply=request(row)
                replies+=1
                try:connection.sendall((json.dumps(reply)+'\n').encode())
                except (BrokenPipeError,ConnectionResetError):
                    with (a.out/'CLIENT-GONE.jsonl').open('a') as log:log.write(json.dumps(dict(op=row['op'],requestId=row.get('requestId'),time=time.monotonic()))+'\n')
                if row['op']=='close':normal=True;break
        if not normal:
            request({'op':'close'})
        process.wait(timeout=10)
    finally:
        if listener:listener.close()
        if sockpath.exists():sockpath.unlink()
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)
        logs.close()
        result=dict(exitCode=process.returncode,normalClose=normal,replies=replies,
                    seconds=time.monotonic()-started,providerGone=process.poll() is not None)
        (a.out/'RELAY-CLOSE.json').write_text(json.dumps(result,indent=2))
    return process.returncode or 0


if __name__=='__main__':
    raise SystemExit(main())
