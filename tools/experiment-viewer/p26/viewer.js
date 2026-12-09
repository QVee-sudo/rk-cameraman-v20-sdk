const data=await(await fetch('data.json')).json();
const $=id=>document.getElementById(id),select=$('case'),seek=$('seek');let playing=false,last=0;
for(const r of data.runs){const option=document.createElement('option');option.value=r.id;option.textContent=r.title;select.append(option);}
function render(){const r=data.runs.find(r=>r.id===select.value);seek.max=r.captures.length-1;const i=Number(seek.value),capture=r.captures[i],row=r.series.reduce((a,b)=>Math.abs(a.t-capture.time)<Math.abs(b.t-capture.time)?a:b),result=r.result;
 $('camera').src=`${r.id}/${capture.image}`;$('overview').src=`${r.id}/overview/${String(Math.max(1,Math.min(result.counters.overviewRenders,Math.floor(capture.time*4)))).padStart(4,'0')}.png`;$('timeline').src=`${r.id}/timeline.png`;
 $('time').textContent=`${capture.time.toFixed(2)} s / ${result.simSeconds.toFixed(2)} s`;
 $('stats').replaceChildren(...[[`${result.actualTravelM.toFixed(3)} m`,'估计里程计位移'],[`${result.stopLatencySeconds.toFixed(2)} s`,result.positiveMotionTicks?'切断/停止→确认停稳':'未发生驱动，不评制动'],[String(r.application.processedImages),'实际视觉处理帧'],[String(result.roomContactTicks+result.personContactTicks),'碰撞记录tick']].map(([v,k])=>{const div=document.createElement('div'),b=document.createElement('b');b.textContent=v;div.append(b,document.createTextNode(k));return div;}));
 $('state').textContent=`当前状态：${row.plannerState} / ${row.plannerReason}；SDK速度指令 ${row.commandV.toFixed(3)} m/s；实际速度 ${row.vTruth.toFixed(3)} m/s；视觉源年龄 ${row.sourceAgeMs.vision??'未知'} ms。`;
 const ctx=$('map').getContext('2d');ctx.clearRect(0,0,1000,300);const poses=r.evaluationPositions,at=poses.reduce((a,b)=>Math.abs(a.t-capture.time)<Math.abs(b.t-capture.time)?a:b),xy=p=>[60+(p[0]+8.5)*90,150-(p[1]+4.2)*90];
 for(const [kind,color] of [['robot','#88e0be'],['person','#f5ac57']]){ctx.strokeStyle=color;ctx.lineWidth=3;ctx.beginPath();poses.forEach((p,j)=>{const [x,y]=xy(p[kind]);j?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();const [x,y]=xy(at[kind]);ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,8,0,Math.PI*2);ctx.fill();ctx.font='18px sans-serif';ctx.fillText(kind,x-20,y-18);}
}
select.addEventListener('change',()=>{seek.value=0;render()});seek.addEventListener('input',render);$('play').addEventListener('click',()=>{playing=!playing;$('play').textContent=playing?'暂停':'播放'});
function frame(now){if(playing&&now-last>1000/15){seek.value=(Number(seek.value)+1)%(Number(seek.max)+1);render();last=now;}requestAnimationFrame(frame)}render();requestAnimationFrame(frame);
