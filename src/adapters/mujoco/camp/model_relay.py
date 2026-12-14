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


def check_reply(reply, operation, backend):
    if not isinstance(reply, dict) or reply.get('op') != operation:
        raise RuntimeError('INVALID_MODEL_REPLY')
    if reply.get('ranging_backend', 'native_depth') != backend:
        raise RuntimeError('MODEL_RANGING_BACKEND_MISMATCH: provider disagrees with relay')
    if backend != 'learned_depth' and reply.get('learnedDepth') is not None:
        raise RuntimeError('UNEXPECTED_LEARNED_DEPTH')


def backend_args(args):
    # Older providers implement the native default and have no backend flag.
    if args.ranging_backend == 'native_depth':
        return []
    flags = ['--ranging-backend', args.ranging_backend]
    if args.ranging_backend == 'learned_depth':
        if not args.metric_source or not args.metric_weights:
            raise ValueError('Explicit existing metric model source and weights required')
        flags.extend(['--metric-source', str(args.metric_source), '--metric-weights', str(args.metric_weights)])
    return flags


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--payload',type=Path,required=True)
    p.add_argument('--work',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--runtime',type=Path,help='Existing model environment config; no automatic installation')
    p.add_argument('--ranging-backend',choices=['native_depth','height_prior','learned_depth'],default='native_depth')
    p.add_argument('--metric-source',type=Path)
    p.add_argument('--metric-weights',type=Path)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    runtime=json.loads((a.runtime or a.payload/'vision/MODEL-RUNTIME.json').read_text())
    frozen=a.payload/'src/adapters/vision/camp-ros/frozen'
    env=dict(os.environ)
    env.update(runtime['originalFullEnvironment'])
    env.update(PYTHONDONTWRITEBYTECODE='1',CUDA_VISIBLE_DEVICES=runtime.get('cudaVisibleDevices','GPU-c2c3a9bc-87fe-4339-4849-39c8b4f5910e'),CUDA_DEVICE_ORDER='PCI_BUS_ID')
    command=[runtime['python'],'-B',str(a.payload/'src/adapters/vision/camp-ros/worker.py'),
      '--frozen-dir',str(frozen),'--stark-source',runtime['starkSource'],
      '--model-ready',str(frozen/'MODEL-READY.json'),'--config',str(frozen/'config.json'),
      '--yolo-weights',runtime['yoloWeights'],'--stark-weights',runtime['starkWeights'],
      '--image-root',str(a.work/'runs'),'--out',str(a.out/'provider'),
      '--max-detector','10','--max-stark','254','--max-forwards','600']
    command.extend(backend_args(a))
    sockpath=Path(os.environ.get('CAMERAMAN_MODEL_SOCKET',str(a.work/'model.sock')))
    if sockpath.exists():raise FileExistsError(sockpath)
    started=time.monotonic()
    logs=(a.out/'provider.stderr').open('xb')
    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=logs,env=env,start_new_session=True)
    def request(row,seconds=60):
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
        check_reply(ready, 'ready', a.ranging_backend)
        (a.out/'MODEL-LOADED.json').write_text(json.dumps(ready))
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
                if row.get('op') not in ('frame','reset','close','status','warmup'):raise ValueError('Public model operation only')
                reply=request(row,seconds=90 if row['op']=='warmup' else 60)
                if row['op'] in ('status','warmup','frame'):
                    check_reply(reply, row['op'], a.ranging_backend)
                if row['op']=='warmup' and reply.get('readiness',{}).get('inferenceReady'):
                    (a.out/'INFERENCE-READY.json').write_text(json.dumps(reply['readiness']))
                replies+=1
                try:connection.sendall((json.dumps(reply)+'\n').encode())
                except (BrokenPipeError,ConnectionResetError):
                    # An abandoned caller cannot undo an already processed frame.
                    # Retain the provider result and continue accepting close/reset.
                    with (a.out/'DISCONNECTED-CLIENTS.jsonl').open('a') as events:
                        events.write(json.dumps(dict(op=row['op'],requestId=row.get('requestId'),replyRetained=True))+'\n')
                if row['op']=='close':normal=True;break
        if not normal:
            request({'op':'close'})
        # The close reply acknowledges the request. EOF releases the input pipe;
        # only the actual child return code below establishes a normal exit.
        process.stdin.close()
        process.wait(timeout=30)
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
