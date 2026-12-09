import {InputStateStore} from '../../../interfaces/sensor-input/state-store.mjs';
import {SensorInputQueue} from '../../../interfaces/sensor-input/queue.mjs';

export class CampInputGateway {
  constructor({sessionId,epoch=1,delays={odometry:20,imu:10,vision:40}}) {
    this.context={sessionId,epoch};this.delays={...delays};this.pending=[];this.lastNow=0;
    this.ages={odometry:150,imu:120,vision:200};
    this.store=new InputStateStore({...this.context,channels:Object.entries(this.ages).map(([id,maxAgeMs])=>({id,maxAgeMs,validatePayload:x=>x!==null&&typeof x==='object'}))});
    this.queues=Object.fromEntries(Object.keys(this.ages).map(id=>[id,new SensorInputQueue({capacity:id==='vision'?1:64,retention:id==='vision'?'latest-sample':'fifo'})]));
    this.counts={enqueued:0,arrived:0,dropped:0,rejected:0};
  }
  enqueue(channelId,seq,sampledAtMs,payload,nowMs,extra={}) {
    if(!(channelId in this.ages)||!Number.isSafeInteger(sampledAtMs)||sampledAtMs<0||sampledAtMs>nowMs||!Number.isSafeInteger(seq)||seq<1)throw new TypeError('Actual source sequence and simulation sample time required');
    const delay=extra.delayMs??this.delays[channelId]??0;
    if(!Number.isSafeInteger(delay)||delay<0||delay>1000)throw new TypeError('Bounded delay required');
    const receivedAtMs=nowMs+delay;
    const m={schema:'cameraman.sensor-input/1',sourceKind:'simulated',...this.context,clockDomain:'simulation-ms',
      channelId,seq,sampledAtMs,reportedAtMs:nowMs,receivedAtMs,expiresAtMs:sampledAtMs+this.ages[channelId],payload:structuredClone(payload)};
    if(this.pending.length>=256){this.counts.dropped++;return false;}
    this.pending.push(m);this.counts.enqueued++;return true;
  }
  advance(nowMs) {
    if(!Number.isSafeInteger(nowMs)||nowMs<this.lastNow)throw new RangeError('Monotonic simulation time required');
    this.lastNow=nowMs;
    const arrivals=this.pending.filter(m=>m.receivedAtMs<=nowMs).sort((a,b)=>a.receivedAtMs-b.receivedAtMs);
    this.pending=this.pending.filter(m=>m.receivedAtMs>nowMs);
    for(const m of arrivals){this.counts.arrived++;const r=this.queues[m.channelId].enqueue(m,nowMs);this.counts.dropped+=r.dropped.length;}
    for(const q of Object.values(this.queues)){
      for(let i=0;i<64;i++){
        const r=q.dequeue(nowMs);this.counts.dropped+=r.dropped.length;
        if(!r.message)break;
        const accepted=this.store.accept({...r.message,consumedAtMs:nowMs},nowMs);
        if(!accepted.accepted)this.counts.rejected++;
      }
    }
    return this.store.snapshot(nowMs);
  }
  snapshot(){return this.store.snapshot(this.lastNow);}
}
