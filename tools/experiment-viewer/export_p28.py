"""Display-only export of actual recordings and already completed permission audits."""
import argparse,hashlib,json,shutil
from pathlib import Path
from PIL import Image,ImageDraw
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
def read(p):return json.loads(p.read_text())
def main():
 p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--runs',nargs='+',required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);runs=[];decodes=0;refs=[]
 for name in a.runs:
  base=a.source/'evidence'/name;result=read(base/'RESULT.json');review=read(a.source/'reviews'/(name+'.json'));assert result['complete'] and not review['violations'];series=read(base/'SERIES.json');captures=[json.loads(s) for s in (base/'CAPTURES.jsonl').read_text().splitlines()];dest=a.out/name;dest.mkdir()
  for folder in ['camera','overview']:shutil.copytree(base/'public'/folder,dest/folder)
  contact=Image.new('RGB',(960,270),'#111c2a')
  for i,t in enumerate([3.,8.,12.]):
   cap=min(captures,key=lambda c:abs(c['time']-t))
   with Image.open(base/cap['image']) as im:contact.paste(im.convert('RGB'),(320*i,0))
   decodes+=1;ImageDraw.Draw(contact).text((320*i+6,245),f"{name} t={cap['time']:.2f}s",fill='white')
  contact.save(dest/'contact.png');fig,ax=plt.subplots(figsize=(10,3.4),layout='constrained');ax.plot([r['t'] for r in series],[r['commandV'] for r in series],label='SDK applied velocity');ax.plot([r['t'] for r in series],[r['physicalV'] for r in series],label='Physical axle velocity (evaluation only)');ax.set(xlabel='Simulation seconds',ylabel='m/s',title=name+' | common typed ROS / Nav2 / SDK');ax.grid(alpha=.2);ax.legend();fig.savefig(dest/'timeline.png',dpi=120);plt.close(fig)
  runs.append(dict(id=name,result=result,review=review,series=series,injections=read(base/'INJECTIONS.json'),captures=[dict(time=c['time'],image=c['image'].replace('public/','')) for c in captures]))
  for f in [base/'RESULT.json',base/'SERIES.json',base/'CAPTURES.jsonl',a.source/'reviews'/(name+'.json')]:refs.append(dict(path=str(f.resolve()),sha256=hashlib.sha256(f.read_bytes()).hexdigest(),size=f.stat().st_size))
 for f in (Path(__file__).parent/'p28').iterdir():shutil.copyfile(f,a.out/f.name)
 (a.out/'data.json').write_text(json.dumps(dict(runs=runs,notice='Engineering samples only; see task resource and cleanup exceptions in the final report.'),ensure_ascii=False));(a.out/'manifest.json').write_text(json.dumps(dict(schema='experiment-viewer/1',stage='P28',inputRefs=refs,displayOnly=True),indent=2));(a.out/'COUNTERS.json').write_text(json.dumps(dict(artifactDecodes=decodes,scientificPredictions=0,physicsSteps=0,nnForwards=0,displaySource='Existing actual camera PNGs and recorded values only')));print(json.dumps(dict(out=str(a.out.resolve()),runs=len(runs),displayDecodes=decodes)))
if __name__=='__main__':main()
