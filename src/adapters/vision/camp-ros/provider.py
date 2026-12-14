"""P26 current-image JSONL provider; frozen C5 model mathematics, no simulator import."""
from pathlib import Path
import os,sys,json,argparse,hashlib,time,types,contextlib,traceback
from model_startup import reset_tracker,warm_models
sys.dont_write_bytecode=True
_STATE={}
MODEL_READY_SHA='3aed9602372921ef5fc121ea766de7b3f02924d5cfbb56c4093eccc6bedd43a1'
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  while b:=f.read(1048576):h.update(b)
 return h.hexdigest()
def save(p,v):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x',encoding='utf8') as f:json.dump(v,f,allow_nan=False,indent=2)
def read_model_ready(path):
 raw=path.read_bytes()
 if hashlib.sha256(raw).hexdigest()!=MODEL_READY_SHA:
  raise ValueError('Frozen model manifest mismatch')
 return json.loads(raw)
def metric_class(args):
 if args.ranging_backend!='learned_depth':return None
 if not args.metric_source or not args.metric_weights:
  raise ValueError('Explicit existing metric model source and weights required')
 # Frozen model code also extends sys.path. Load only the sibling adapter.
 import importlib.util
 spec=importlib.util.spec_from_file_location('metric_depth',Path(__file__).resolve().with_name('metric_depth.py'))
 module=importlib.util.module_from_spec(spec)
 spec.loader.exec_module(module)
 return module.MetricDepth
def main():
 p=argparse.ArgumentParser();
 for n in ['frozen-dir','stark-source','model-ready','config','yolo-weights','stark-weights','image-root','out']:p.add_argument('--'+n,type=Path,required=True)
 p.add_argument('--ranging-backend',choices=['native_depth','height_prior','learned_depth'],default='native_depth');p.add_argument('--metric-source',type=Path);p.add_argument('--metric-weights',type=Path);p.add_argument('--device',default='cuda:0');p.add_argument('--max-detector',type=int,default=24);p.add_argument('--max-stark',type=int,default=300);p.add_argument('--max-forwards',type=int,default=600);a=p.parse_args();out=a.out.resolve();out.mkdir(parents=True,exist_ok=False);_STATE['out']=out;_STATE['counts']=dict(personDetectorForwards=0,starkImages=0,decodedImages=0);image_root=a.image_root.resolve();fd=a.frozen_dir.resolve()
 assert 0<a.max_detector<=24 and 0<a.max_stark<=300 and 0<a.max_forwards<=600
 for key in ['YOLO_CONFIG_DIR','MPLCONFIGDIR','TORCH_HOME','TORCH_EXTENSIONS_DIR','XDG_CACHE_HOME','CUDA_CACHE_PATH','TMPDIR','TEMP','TMP']:
  d=out/'cache'/key;d.mkdir(parents=True);os.environ[key]=str(d)
 os.environ.update(PYTHONDONTWRITEBYTECODE='1',YOLO_AUTOINSTALL='false',OMP_NUM_THREADS='2',MKL_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1')
 sys.path.insert(0,str(fd));ready=read_model_ready(a.model_ready);cfg=json.loads(a.config.read_bytes())
 for name in ['common.py','protocol.py','models.py','device_source.py']:
  if sha(fd/name)!=ready['adapterSourceSha256'][name]:raise ValueError('Frozen provider source mismatch: '+name)
 for name,path in [('yolo',a.yolo_weights),('stark',a.stark_weights)]:
  if sha(path)!=ready['weights'][name]['sha256']:raise ValueError('Model weight mismatch: '+name)
 if sha(a.config)!=ready['configSha256']:raise ValueError('Model config mismatch')
 if cfg['stark']['templateUpdateIntervals']!=[200] or cfg['stark']['publicScoreStrictlyGreater']!=.25 or cfg['stark']['templateUpdateScoreStrictlyGreater']!=.5:
  raise ValueError('Unexpected STARK configuration')
 MetricDepth=metric_class(a)
 # The immutable legacy tracker still uses assertions for validation inside
 # its model loaders. Never run those loaders with their checks removed.
 if sys.flags.optimize:
  raise RuntimeError('Frozen YOLO/STARK provider requires Python without -O')
 permitted=set();root=out.parent
 def audit(event,args):
  if event=='socket.connect':raise PermissionError('P26 model offline')
  if event=='open' and isinstance(args[0],(str,bytes)):
   q=Path(os.fsdecode(args[0])).resolve();mode,flags=args[1:3];writing=(isinstance(mode,str) and any(c in mode for c in 'wax+')) or isinstance(flags,int) and flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND)
   if writing and not q.is_relative_to(out):raise PermissionError('Fresh model output/cache only: '+str(q))
   if not writing and q.suffix.lower() in ['.png','.jpg','.jpeg'] and q not in permitted:raise PermissionError('Only current public bound RGB')
   if not writing and 'private' in q.parts:raise PermissionError('No private GT')
 sys.addaudithook(audit)
 import torch,cv2,numpy as np
 torch.set_num_threads(2);torch.set_num_interop_threads(1);torch.manual_seed(0);torch.set_grad_enabled(False);cv2.setNumThreads(1);cv2.ocl.setUseOpenCL(False);device=torch.device(a.device)
 if device.type=='cuda':
  torch.cuda.set_device(device);torch.cuda.set_per_process_memory_fraction(min(1.,3*1024**3/torch.cuda.get_device_properties(device).total_memory),device);torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False;torch.backends.cudnn.benchmark=False;torch.set_float32_matmul_precision('highest')
 from models import YOLO,STARK,Calls
 calls=Calls(torch,device,out/'top-events.jsonl');_STATE['calls']=calls;original_wrap=calls.wrap
 def wrap(fn,kind):
  old=original_wrap(fn,kind)
  def bounded(*args,**kwargs):
   if sum(calls.counts.values())>=a.max_forwards:raise RuntimeError('Total NN cap before forward')
   return old(*args,**kwargs)
  return bounded
 calls.wrap=wrap;counts=_STATE['counts'];ys=out/'yolo';ss=out/'stark';ys.mkdir();ss.mkdir()
 with contextlib.redirect_stdout(sys.stderr):
  yolo=YOLO(types.SimpleNamespace(weights=a.yolo_weights,device=str(device)),cfg['yolo'],ready,torch,cv2,np,ys,calls)
  stark=STARK(types.SimpleNamespace(weights=a.stark_weights,stark_source_root=a.stark_source,device=str(device)),cfg['stark'],ready,torch,cv2,np,ss,calls)
 metric=None
 if MetricDepth is not None:
  with contextlib.redirect_stdout(sys.stderr):metric=MetricDepth(a.metric_source,a.metric_weights,out/'metric-depth',torch,cv2,np,calls)
 active=None;last=None;closed=False;complete=False;seq=0;usedRuns=set();usedRequests=set();warmup_attempted=False
 readiness=dict(state='MODEL_LOADED',inferenceReady=False,trackingStateReset=True)
 def decode_public(f):
  assert f['schema']=='v1-public-frame/0.1' and f['width']>0 and f['height']>0
  path=(image_root/f['imagePath']).resolve();assert path.is_relative_to(image_root);permitted.add(path)
  try:
   data=path.read_bytes();assert hashlib.sha256(data).hexdigest()==f['imageSha256'];counts['decodedImages']+=1;bgr=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR);assert bgr is not None and bgr.shape==(f['height'],f['width'],3);return cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
  finally:permitted.clear()
 def charge_detector():
  if counts['personDetectorForwards']>=a.max_detector:raise RuntimeError('Detector cap before warmup')
  counts['personDetectorForwards']+=1
 def charge_tracker():
  if counts['starkImages']>=a.max_stark:raise RuntimeError('Tracker cap before warmup')
  counts['starkImages']+=1
 save(out/'MODEL-LOAD.json',dict(stage='V20-DEPLOY-P26',device=str(device),torch=torch.__version__,python=sys.executable,PYTHONPATH=os.environ.get('PYTHONPATH'),modelLoads=3 if metric is not None else 2,ranging_backend=a.ranging_backend,implicitWarmups=0,weights=dict(yolo=sha(a.yolo_weights),stark=sha(a.stark_weights)),source=dict(models=sha(fd/'models.py'),config=sha(a.config)),noSimulationApp=True))
 print(json.dumps(dict(op='ready',schema='p26-visual-provider/1',device=str(device),source='YOLO-public-person then original STARK B200',implicitWarmups=0,readiness=readiness,ranging_backend=a.ranging_backend)),flush=True)
 try:
  for line in sys.stdin:
   r=json.loads(line);op=r['op']
   if op=='close':complete=True;closed=True;print(json.dumps(dict(op='close',complete=True)),flush=True);break
   if op=='status':print(json.dumps(dict(op='status',readiness=readiness,ranging_backend=a.ranging_backend)),flush=True);continue
   if op=='warmup':
    assert active is None and last is None and not warmup_attempted,'Warmup is startup-only; never reset an active track'
    warmup_attempted=True;f=r['frame'];rgb=decode_public(f)
    with torch.inference_mode(),contextlib.redirect_stdout(sys.stderr):
     readiness=warm_models(yolo,stark,rgb,f,calls,budget_ms=r.get('budgetMs',800),before_detector=charge_detector,before_tracker=charge_tracker)
    save(out/'WARMUP.json',readiness)
    print(json.dumps(dict(op='warmup',readiness=readiness,ranging_backend=a.ranging_backend),allow_nan=False),flush=True);continue
   if op=='reset':
    active=None;last=None;reset_tracker(stark);print(json.dumps(dict(op='reset',waitingInitialization=True)),flush=True);continue
   assert op=='frame';assert r['requestId'] not in usedRequests;usedRequests.add(r['requestId']);assert type(r['shotEpoch']) in (str,int) and not isinstance(r['shotEpoch'],bool);f=r['frame'];seq+=1;assert f['schema']=='v1-public-frame/0.1' and type(f['frameIndex']) is int and f['width']>0 and f['height']>0
   if readiness['inferenceReady']:
    assert readiness['inputShape']==[f['height'],f['width'],3],'New image dimensions require a new startup check'
   elif seq==1:print('WARNING COLD_START: MODEL_LOADED is not INFERENCE_READY; legacy caller has skipped startup warmup',file=sys.stderr,flush=True)
   rgb=decode_public(f)
   assert last is None and f['frameIndex']==0 or last is not None and f['frameIndex']==last['frameIndex']+1 and f['capturedAtSimSeconds']>last['capturedAtSimSeconds']
   if active is not None:assert active['runId']==f['runId'] and active['shotEpoch']==r['shotEpoch'] and active['selection']['streamId']==f['streamId']
   calls.context=dict(phase='control-observation',runId=f['runId'],frameIndex=f['frameIndex'],shotEpoch=r['shotEpoch'],requestId=r['requestId'],imageSha256=f['imageSha256']);det=None;start=time.perf_counter_ns()
   with torch.inference_mode(),contextlib.redirect_stdout(sys.stderr):
    if active is None:
     assert f['runId'] not in usedRuns;usedRuns.add(f['runId'])
     assert counts['personDetectorForwards']<a.max_detector;counts['personDetectorForwards']+=1;det,_=yolo.process(rgb,f);persons=[(d['score'],i,d) for i,d in enumerate(det['detections']) if d['classId']==0];persons.sort(key=lambda x:(-x[0],x[1]))
     if not persons or len(persons)>1 and persons[0][0]-persons[1][0]<=1e-9:raise RuntimeError('No unique highest public person; no GT fallback')
     chosen=persons[0];selection=dict(selectionId=r['selectionId'],logicalSubjectId='selected-person',streamId=f['streamId'],frameIndex=0,initBoxPixels=chosen[2]['bboxPixels'],initializationSource='YOLO_detection');active=dict(runId=f['runId'],shotEpoch=r['shotEpoch'],selection=selection)
    assert counts['starkImages']<a.max_stark;counts['starkImages']+=1;v,timing=stark.process(rgb,f,active['selection'])
   end=time.perf_counter_ns();last=dict(f)
   result=dict(schema='v1-model-result/0.1',runId=f['runId'],shotEpoch=r['shotEpoch'],requestId=r['requestId'],sessionSequence=seq,modelRunId=r.get('modelRunId','P26-provider'),model='stark',backend=stark.provenance['backend'],streamId=f['streamId'],frameIndex=f['frameIndex'],sourceFrameIndex=f['frameIndex'],imageSha256=f['imageSha256'],width=f['width'],height=f['height'],capturedAtSimSeconds=f['capturedAtSimSeconds'],status='ok',error=None,actualDevice=str(device),dtype='float32',serverStartedMonotonicNs=start,serverFinishedMonotonicNs=end,timing=timing,identityConfirmed=False,world=None)|v
   learned=None
   if metric:
    calls.context=dict(calls.context,backend='learned_depth')
    with contextlib.redirect_stdout(sys.stderr):learned=metric.predict(rgb,f,result.get('bboxPixels'))
   reply=dict(op='frame',selection=active['selection'],detection=det,result=result,ranging_backend=a.ranging_backend,learnedDepth=learned);print(json.dumps(reply,allow_nan=False),flush=True)
   with (out/'frames.jsonl').open('a') as log:log.write(json.dumps(dict(frame=f,reply=reply),allow_nan=False)+'\n')
 finally:
  save(out/'COUNTERS.json',dict(stage='V20-DEPLOY-P26',complete=complete,closedByRequest=closed,knownActual=counts|dict(STARK=counts['starkImages'],detector=counts['personDetectorForwards'],NNforward=sum(calls.counts.values())),topForwardCounts=calls.counts,topForwardCompleted=calls.completed,unknownRetainedByExecutionOwner=not complete,newAppearance=0))
if __name__=='__main__':
 try:main()
 except BaseException as e:
  out=_STATE.get('out');calls=_STATE.get('calls');c=_STATE.get('counts',dict(personDetectorForwards=0,starkImages=0,decodedImages=0))
  if out is not None:
   if not (out/'COUNTERS.json').exists():save(out/'COUNTERS.json',dict(stage='V20-DEPLOY-P26',complete=False,knownActual=c|dict(STARK=c['starkImages'],detector=c['personDetectorForwards'],NNforward=sum(calls.counts.values()) if calls else 0),topForwardCounts=calls.counts if calls else {},unknownRetainedByExecutionOwner=True))
   if not (out/'FAILURE.json').exists():save(out/'FAILURE.json',dict(error=repr(e),traceback=traceback.format_exc()))
  raise
