"""Export original P27 recordings only; no model, ROS, physics or control imports."""
import argparse,hashlib,json,shutil
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image,ImageDraw
def read(p):return json.loads(p.read_text())
def main():
 p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--runs',nargs='+',required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);runs=[];decodes=0
 matrix=read(a.source/'matrix-review/REVIEW.json');replay=read(a.source/'replay-review/REVIEW.json');live_review=read(a.source/'live-review-r1/REVIEW.json')
 for name in a.runs:
  b=a.source/name;dest=a.out/name;dest.mkdir();result=read(b/'RESULT.json');series=read(b/'SERIES.json');captures=[json.loads(x) for x in (b/'CAPTURES.jsonl').read_text().splitlines()];feedback=read(b/'FEEDBACK.json')
  for folder in ['camera','overview']:shutil.copytree(b/'public'/folder,dest/folder)
  x=[r['t'] for r in series];fig,ax=plt.subplots(2,1,figsize=(10,6),sharex=True,layout='constrained')
  ax[0].plot(x,[r['commandV'] for r in series],label='SDK applied v');ax[0].plot(x,[r['physicalV'] for r in series],label='physical axle v (evaluation)');ax[0].legend();ax[0].set_ylabel('m/s')
  ax[1].step(x,[r['commandV']!=0 or r['commandW']!=0 for r in series],where='post',label='nonzero authorized motion');ax[1].set_xlabel('Simulation seconds');ax[1].legend()
  injections=read(b/'INJECTIONS.json')
  for plot in ax:
   plot.grid(alpha=.2)
   for event in injections:plot.axvline(event['simNs']/1e9,color='red',ls='--')
  fig.suptitle(name+' | real recording, original 150ms deadlines');fig.savefig(dest/'timeline.png',dpi=120);plt.close(fig)
  frames=[]
  for cap in captures[::6]:
   with Image.open(b/cap['image']) as im:original=im.convert('RGB')
   decodes+=1;frame=Image.new('RGB',(320,285),'#142334');frame.paste(original,(0,0));r=min(series,key=lambda r:abs(r['t']-cap['time']));d=ImageDraw.Draw(frame)
   d.text((6,242),f"{name} t={r['t']:.2f}s SDK v={r['commandV']:.3f}",fill='white');d.text((6,260),r['executionState'],fill='#ffd27f');frames.append(frame)
  if frames:frames[0].save(dest/'replay.gif',save_all=True,append_images=frames[1:],duration=400,loop=0,optimize=False)
  contact=Image.new('RGB',(960,270),'#142334')
  for j,target in enumerate([6.5,8.,11.]):
   cap=min(captures,key=lambda c:abs(c['time']-target))
   with Image.open(b/cap['image']) as im:contact.paste(im.convert('RGB'),(j*320,0))
   decodes+=1;ImageDraw.Draw(contact).text((j*320+6,245),f"actual camera {cap['time']:.2f}s",fill='white')
  contact.save(dest/'contact.png')
  runs.append(dict(id=name,result=result,series=series,feedback=feedback,injections=injections,captures=[dict(time=c['time'],image=c['image'].replace('public/','')) for c in captures]))
 fig,axes=plt.subplots(7,2,figsize=(13,15),layout='constrained')
 for axis,case in zip(axes.flat,matrix['cases']):
  t=case['trace'];axis.plot([r['simNs']/1e9 for r in t],[r['commandV'] for r in t],label='SDK v');axis.plot([r['simNs']/1e9 for r in t],[r['physicalV'] for r in t],label='physical v');axis.axvline(case['injectionSim'],color='red',ls='--');axis.set_title(case['case']);axis.grid(alpha=.2)
 axes.flat[-1].axis('off');axes.flat[0].legend();fig.suptitle('Actual ROS / MuJoCo engineering fault matrix (scripted targets)');fig.savefig(a.out/'fault-matrix.png',dpi=110);plt.close(fig)
 (a.out/'data.json').write_text(json.dumps(dict(runs=runs,matrix=matrix,replay=replay,liveReview=live_review),ensure_ascii=False),encoding='utf8')
 for name in ['index.html','viewer.js','viewer.css']:shutil.copyfile(Path(__file__).parent/'p27'/name,a.out/name)
 manifest=dict(schema='experiment-viewer/1',stage='CAMP-CONTROL-P27',scope='Recorded actual simulation only; read-only; no hardware or real-time claim',files=[])
 for f in sorted(a.out.rglob('*')):
  if f.is_file():manifest['files'].append(dict(path=f.relative_to(a.out).as_posix(),size=f.stat().st_size,sha256=hashlib.sha256(f.read_bytes()).hexdigest()))
 (a.out/'manifest.json').write_text(json.dumps(manifest,indent=2));(a.out/'DISPLAY-COUNTERS.json').write_text(json.dumps(dict(imageDecodes=decodes,physicsSteps=0,NN=0,purpose='original recorded display')));print(json.dumps(dict(runs=len(runs),imageDecodes=decodes)))
if __name__=='__main__':main()
