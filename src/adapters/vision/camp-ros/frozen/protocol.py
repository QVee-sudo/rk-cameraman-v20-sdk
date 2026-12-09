"""Strict public input whitelist and artificial coordinate arithmetic helpers."""
from common import safe_image,box_valid
import math
FRAME_KEYS={'schema','runId','streamId','frameIndex','imagePath','imageSha256','width','height','colorSpace','channelOrder','capturedAtSimSeconds','sourceFPS','captureMode'}
def frames(rows,root):
 seen=set();out=[];last={}
 for r in rows:
  if set(r)!=FRAME_KEYS:raise ValueError('Public frame fields differ; GT/scene metadata forbidden: '+str(sorted(set(r)-FRAME_KEYS)))
  assert r['schema']=='v1-rgb-frame/0.1' and r['colorSpace']=='sRGB' and r['channelOrder']=='RGB';assert r['captureMode'] in ['offline-render-capture','offline-real-reference'];assert type(r['frameIndex']) is int and r['frameIndex']>=0;assert type(r['width']) is int and type(r['height']) is int and min(r['width'],r['height'])>0;assert math.isfinite(r['capturedAtSimSeconds']) and r['capturedAtSimSeconds']>=0;fps=r['sourceFPS'];assert set(fps)=={'numerator','denominator'} and type(fps['numerator']) is int and type(fps['denominator']) is int and min(fps.values())>0
  assert len(r['imageSha256'])==64 and all(x in '0123456789abcdef' for x in r['imageSha256']);key=(r['streamId'],r['frameIndex']);assert key not in seen;seen.add(key);previous=last.get(r['streamId']);assert previous is None or r['frameIndex']>previous[0] and r['capturedAtSimSeconds']>previous[1];last[r['streamId']]=(r['frameIndex'],r['capturedAtSimSeconds']);out.append((r,safe_image(root,r['imagePath'])))
 return out
def selections(value,rows):
 if value is None:return {}
 assert set(value)=={'schema','selections'} and value['schema']=='v1-sot-selections/0.1';result={}
 for s in value['selections']:
  assert set(s)=={'selectionId','logicalSubjectId','streamId','frameIndex','initBoxPixels','initializationSource'};assert s['streamId'] not in result and box_valid(s['initBoxPixels']);assert s['initializationSource'] in ['manual','first-frame-GT-allowed'];first=next(r for r,_ in rows if r['streamId']==s['streamId']);assert first['frameIndex']==s['frameIndex'];x,y,w,h=s['initBoxPixels'];assert x>=0 and y>=0 and x+w<=first['width'] and y+h<=first['height'];result[s['streamId']]=s
 return result
def letterbox_geometry(width,height,size=640):
 gain=min(size/height,size/width);rw=round(width*gain);rh=round(height*gain);dw=(size-rw)/2;dh=(size-rh)/2;return dict(gain=gain,resizeWidth=rw,resizeHeight=rh,padLeft=round(dw-.1),padTop=round(dh-.1),padRight=round(dw+.1),padBottom=round(dh+.1),target=[size,size])
def unletterbox(box,geo,width,height):
 x1,y1,x2,y2=box;g=geo['gain'];x1=max(0,min(width,(x1-geo['padLeft'])/g));x2=max(0,min(width,(x2-geo['padLeft'])/g));y1=max(0,min(height,(y1-geo['padTop'])/g));y2=max(0,min(height,(y2-geo['padTop'])/g));return [x1,y1,x2-x1,y2-y1]
