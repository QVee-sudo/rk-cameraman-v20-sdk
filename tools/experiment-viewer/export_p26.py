"""Read completed P26 captures/traces. No simulation, inference, or control."""
import argparse,hashlib,json,shutil,re
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image,ImageDraw

def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--runs',type=Path,help='Optional registered [{id,title}] list for another camp recording');a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False);runs=[];reads=0
    selected=[('normal-d','当前接线：正常运行 / 9秒停止'),('outage-b','当前接线：6秒视觉断流'),('normal-c','原接线：参考间歇清空 / 正常'),('outage-a','原接线：参考间歇清空 / 断流')]
    if (a.source/'outage-short-a/RESULT.json').exists():selected.append(('outage-short-a','6秒短记录：无驱动，不能评制动'))
    if a.runs:selected=[(r['id'],r['title']) for r in json.loads(a.runs.read_text(encoding='utf8'))]
    for name,title in selected:
        if not re.fullmatch(r'[A-Za-z0-9-]+',name):raise ValueError('Simple registered run identifiers required')
        b=a.source/name;dest=a.out/name;dest.mkdir()
        result=json.loads((b/'RESULT.json').read_text());app=json.loads((b/'APPLICATION.json').read_text());series=json.loads((b/'SERIES.json').read_text())
        captures=[json.loads(x) for x in (b/'CAPTURES.jsonl').read_text().splitlines()]
        physics=[json.loads(x) for x in (b/'private/PHYSICS.jsonl').read_text().splitlines()]
        for folder in ['camera','overview']:
            shutil.copytree(b/'public'/folder,dest/folder)
        x=[r['t'] for r in series];fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True,layout='constrained')
        axes[0].plot(x,[r['commandV'] for r in series],label='SDK command v');axes[0].plot(x,[r['vTruth'] for r in series],label='physical axle v (evaluation only)');axes[0].set_ylabel('m/s');axes[0].legend(loc='upper left')
        for source in ['vision','odometry','imu']:
            axes[1].plot(x,[r['sourceAgeMs'].get(source) for r in series],label=source)
        axes[1].axhline(200,color='gray',ls=':',label='vision TTL 200ms');axes[1].set_ylim(0,400);axes[1].set_ylabel('sample age (ms)');axes[1].legend(loc='upper left')
        axes[2].plot(x,[1 if r['referenceSequence'] is not None else 0 for r in series],label='upper reference present');axes[2].set_ylabel('reference');axes[2].set_xlabel('simulation seconds')
        for ax in axes:ax.axvline(result['stopRequestedAt'],color='red',ls='--');ax.grid(alpha=.2)
        fig.suptitle(name+' | actual trace; red = stop / input cut');fig.savefig(dest/'timeline.png',dpi=120);plt.close(fig)
        frames=[]
        for capture in captures[::3]:
            with Image.open(b/capture['image']) as im:frame=im.convert('RGB')
            reads+=1;row=min(series,key=lambda r:abs(r['t']-capture['time']))
            canvas=Image.new('RGB',(320,280),'#12202d');canvas.paste(frame,(0,0));draw=ImageDraw.Draw(canvas)
            draw.text((6,243),f"{name} t={capture['time']:.2f}s  v={row['vTruth']:.3f}m/s",fill='white')
            draw.text((6,260),row['plannerReason'],fill='#f3c77c');frames.append(canvas)
        frames[0].save(dest/'replay.gif',save_all=True,append_images=frames[1:],duration=200,loop=0,optimize=False)
        contact=Image.new('RGB',(960,280),'#12202d')
        for i,index in enumerate([min(29,len(captures)-1),len(captures)//2,max(0,len(captures)-16)]):
            cap=captures[index]
            with Image.open(b/cap['image']) as im:contact.paste(im.convert('RGB'),(i*320,0))
            reads+=1;ImageDraw.Draw(contact).text((i*320+8,250),f"actual camera t={cap['time']:.2f}s",fill='white')
        contact.save(dest/'contact.png')
        runs.append(dict(id=name,title=title,result=result,application=app,series=series,
            evaluationPositions=[dict(t=r['t'],robot=r['worldRobot'][:2],person=r['worldPerson']) for r in physics],
            captures=[dict(time=c['time'],image='camera/'+Path(c['image']).name) for c in captures]))
    (a.out/'data.json').write_text(json.dumps(dict(runs=runs),ensure_ascii=False),encoding='utf8')
    for name in ['index.html','viewer.js','viewer.css']:
        shutil.copyfile(Path(__file__).parent/'p26'/name,a.out/name)
    manifest=dict(schema='experiment-viewer/1',stage='CAMP-ROS-P26',scope='Actual recorded captures and traces; no live control; simulation clock, not hard real time',files=[])
    for path in sorted(a.out.rglob('*')):
        if path.is_file():manifest['files'].append(dict(path=path.relative_to(a.out).as_posix(),size=path.stat().st_size,sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    (a.out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    (a.out/'DISPLAY-COUNTERS.json').write_text(json.dumps(dict(imageDecodes=reads,modelForwards=0,physicsSteps=0,purpose='Recorded display only'),indent=2))
    print(json.dumps(dict(runs=len(runs),imageDecodes=reads,output=str(a.out))))

if __name__=='__main__':main()
