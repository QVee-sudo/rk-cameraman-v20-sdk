"""Fixed FP32 YOLO and original STARK320, batch1, no implicit warmup/download."""
import time,hashlib,types,importlib.metadata
from pathlib import Path
from common import read,write,line,sha,box_valid
from protocol import letterbox_geometry
def sync(torch,device):
 if device.type=='cuda':torch.cuda.synchronize(device)
def tensor_hash(t):return hashlib.sha256(t.detach().cpu().contiguous().numpy().tobytes()).hexdigest()
class Calls:
 def __init__(self,torch,device,path):self.torch=torch;self.device=device;self.path=path;self.context={};self.counts={};self.completed={};self.ms=0.;self.shapes=[]
 def wrap(self,fn,kind):
  def wrapped(*args,**kwargs):
   sync(self.torch,self.device);start=time.perf_counter_ns();self.counts[kind]=self.counts.get(kind,0)+1;ordinal=self.counts[kind];line(self.path,dict(event='start',kind=kind,ordinal=ordinal,**self.context,serverMonotonicNs=start));out=fn(*args,**kwargs);sync(self.torch,self.device);end=time.perf_counter_ns();elapsed=(end-start)/1e6;self.ms+=elapsed;self.completed[kind]=self.completed.get(kind,0)+1;line(self.path,dict(event='finish',kind=kind,ordinal=ordinal,**self.context,serverMonotonicNs=end,ms=elapsed));return out
  return wrapped
def strict_fingerprint(net,reference,torch,out):
 actual=net.state_dict();keys=set(actual);assert keys==set(reference);meta={}
 for k,t in reference.items():
  a=actual[k].detach().cpu();b=t.detach().cpu();assert a.shape==b.shape and a.dtype==b.dtype and torch.equal(a,b),k;meta[k]=dict(shape=list(a.shape),dtype=str(a.dtype),sha256=tensor_hash(a))
 write(out/'TENSORS.json',dict(strict=True,missingKeys=[],unexpectedKeys=[],tensors=meta));return meta
class YOLO:
 def __init__(self,args,cfg,ready,torch,cv2,np,out,calls):
  assert importlib.metadata.version('ultralytics')==cfg['ultralytics'];from ultralytics.data.augment import LetterBox
  from ultralytics.utils import nms,ops
  checkpoint=torch.load(args.weights,map_location='cpu',weights_only=False);net=checkpoint.get('ema') or checkpoint['model'];net=net.float().eval();reference={k:v.detach().cpu().clone() for k,v in net.state_dict().items()};loaded=net.load_state_dict(reference,strict=True);assert not loaded.missing_keys and not loaded.unexpected_keys;strict_fingerprint(net,reference,torch,out);del reference,checkpoint
  self.net=net.to(args.device).eval();self.torch=torch;self.cv2=cv2;self.np=np;self.device=torch.device(args.device);self.cfg=cfg;self.ops=ops;self.nms=nms;self.letter=LetterBox(new_shape=(640,640),auto=False,scale_fill=False,scaleup=True,center=True,stride=32);self.calls=calls;self.predict=calls.wrap(self.net,'YOLO-forward');self.names=self.net.names;assert self.names[0]=='person' and self.names[16]=='dog';assert all(p.dtype==torch.float32 and p.device==self.device for p in self.net.parameters());self.provenance=dict(backend='ultralytics-yolov8n-direct-FP32-unfused',strictStateDict=True,implicitWarmups=0,device=str(self.device),dtype='torch.float32',fuse=False,classes='all80-no-GT-filter',names=self.names)
 def process(self,rgb,row,selection=None):
  torch=self.torch;sync(torch,self.device);t=time.perf_counter();image=self.letter(image=rgb);tensor=torch.from_numpy(self.np.ascontiguousarray(image.transpose(2,0,1))).to(self.device).float().unsqueeze(0)/255.;sync(torch,self.device);pre=(time.perf_counter()-t)*1000;self.calls.ms=0.;raw=self.predict(tensor);inference=self.calls.ms;sync(torch,self.device);t=time.perf_counter();output=self.nms.non_max_suppression(raw,.25,.7,classes=None,agnostic=False,multi_label=False,max_det=300,nc=80)[0];network=raw[0] if isinstance(raw,(list,tuple)) else raw;shape=list(network.shape);rawhash=tensor_hash(network);detections=[];geo=letterbox_geometry(row['width'],row['height'])
  if len(output):output[:,:4]=self.ops.scale_boxes(tensor.shape[2:],output[:,:4],rgb.shape)
  for record in output.detach().cpu().tolist():
   x1,y1,x2,y2,score,cls=record[:6];idx=int(cls);box=[x1,y1,x2-x1,y2-y1]
   if not box_valid(box):raise ValueError('Invalid post-NMS geometry')
   detections.append(dict(classId=idx,label=self.names[idx],score=score,bboxPixels=box,bbox=dict(x=x1/row['width'],y=y1/row['height'],w=(x2-x1)/row['width'],h=(y2-y1)/row['height'])))
  sync(torch,self.device);post=(time.perf_counter()-t)*1000;return dict(detections=detections,networkRawShape=shape,networkRawSha256=rawhash,inputTensorShape=list(tensor.shape),inputTensorDevice=str(tensor.device),inputTensorDtype=str(tensor.dtype),inputTensorSha256=tensor_hash(tensor),letterbox=geo),dict(preprocessMs=pre,inferenceMs=inference,postprocessMs=post)
class STARK:
 def __init__(self,args,cfg,ready,torch,cv2,np,out,calls):
  from device_source import load
  source=Path(args.stark_source_root);pins=ready['starkSourceSha256']
  for rel,h in pins.items():assert sha(source/rel)==h,rel
  klass,diff=load(source,torch.device(args.device),pins);from lib.config.stark_st2.config import cfg as author,update_config_from_file
  yaml=source/'experiments/stark_st2/baseline.yaml';assert sha(yaml)==cfg['configSha256'];update_config_from_file(str(yaml));assert author.DATA.SEARCH.SIZE==author.TEST.SEARCH_SIZE==320 and author.TEST.TEMPLATE_SIZE==128 and author.TEST.SEARCH_FACTOR==5 and author.TEST.TEMPLATE_FACTOR==2 and author.TEST.UPDATE_INTERVALS.LASOT==[200];params=types.SimpleNamespace(cfg=author,checkpoint=str(args.weights),template_factor=2.,template_size=128,search_factor=5.,search_size=320,save_all_boxes=False);self.tracker=klass(params,'lasot');net=self.tracker.network;reference=torch.load(args.weights,map_location='cpu',weights_only=False)['net'];strict_fingerprint(net,reference,torch,out);del reference;self.torch=torch;self.device=torch.device(args.device);self.calls=calls;self.initialized=set();self.failed=set();self.current=None;self.prems=0.;self.inputs=[];self.outputs=[];self.crops=[];self.cfg=cfg
  assert all(p.device==self.device and p.dtype==torch.float32 for p in net.parameters());assert net.box_head.coord_x.device==self.device and net.box_head.coord_y.device==self.device;assert net.box_head.feat_sz==net.feat_sz_s==20 and net.feat_len_s==400
  def observe(fn,name):
   wrapped=calls.wrap(fn,name)
   def run(*a,**k):
    if name=='STARK-backbone':self.inputs.append(dict(shape=list(a[0].tensors.shape),device=str(a[0].tensors.device),dtype=str(a[0].tensors.dtype),sha256=tensor_hash(a[0].tensors)))
    out=wrapped(*a,**k)
    if name=='STARK-transformer':self.outputs.append(dict(normalizedBoxes=out[0]['pred_boxes'].detach().cpu().view(-1).tolist(),rawLogits=out[0]['pred_logits'].detach().cpu().view(-1).tolist()))
    return out
   return run
  net.forward_backbone=observe(net.forward_backbone,'STARK-backbone');net.forward_transformer=observe(net.forward_transformer,'STARK-transformer')
  module=__import__('sys').modules['lib.test.tracker.stark_st'];original=module.sample_target
  def sample(*a,**k):
   sync(torch,self.device);t=time.perf_counter();out=original(*a,**k);self.prems+=(time.perf_counter()-t)*1000;self.crops.append(dict(inputBox=list(a[1]),factor=a[2],outputSize=k.get('output_sz'),resizeFactor=out[1],shape=list(out[0].shape)));return out
  module.sample_target=sample;preprocessor=self.tracker.preprocessor;original_process=preprocessor.process
  def pre(*a,**k):
   sync(torch,self.device);t=time.perf_counter();out=original_process(*a,**k);sync(torch,self.device);self.prems+=(time.perf_counter()-t)*1000;return out
  preprocessor.process=pre;self.provenance=dict(backend='STARK-ST50/stark_st2-author-device-adapter',strictStateDict=True,device=str(self.device),dtype='torch.float32',sourceDeviceChanges=diff,searchSize=320,templateSize=128,searchFactor=5.,templateFactor=2.,updateIntervals=[200],gridDevice=str(net.box_head.coord_x.device),implicitWarmups=0)
 def process(self,rgb,row,selection=None):
  stream=row['streamId'];assert selection is not None,'SOT needs exactly one registered selection per stream';self.calls.ms=0.;self.prems=0.;self.inputs.clear();self.outputs.clear();self.crops.clear();sync(self.torch,self.device);t=time.perf_counter();initialized=stream not in self.initialized
  if initialized:
   assert stream!=self.current and stream not in self.failed;assert row['frameIndex']==selection['frameIndex'];self.tracker.initialize(rgb,dict(init_bbox=list(selection['initBoxPixels'])));self.initialized.add(stream);self.current=stream;rawbox=list(selection['initBoxPixels']);score=None;public=None;state='uninitialized'
  else:
   assert self.current==stream,'SOT streams must be contiguous, no hidden resets';result=self.tracker.track(rgb);rawbox=result['target_bbox'];score=result['conf_score'];assert box_valid(rawbox) and math_isfinite(score);public=rawbox if score>.25 else None;state='tracked' if public is not None else 'lost'
  sync(self.torch,self.device);total=(time.perf_counter()-t)*1000;result=dict(selectionId=selection['selectionId'],logicalSubjectId=selection['logicalSubjectId'],state=state,bboxPixels=public,rawBBox=rawbox,rawScore=score,publicScoreStrictlyGreater=.25,sourceFrameIndex=row['frameIndex'],sourceTTLSeconds=.4,initialization=initialized,trackId=None,identityConfirmed=False,world=None,processingIndex=self.tracker.frame_id,templateIntervals=list(self.tracker.update_intervals),networkInputs=list(self.inputs),networkOutputs=list(self.outputs),crops=list(self.crops));return result,dict(preprocessMs=self.prems,inferenceMs=self.calls.ms,postprocessMs=max(0.,total-self.prems-self.calls.ms))
def math_isfinite(x):
 import math
 return isinstance(x,(float,int)) and math.isfinite(x)
