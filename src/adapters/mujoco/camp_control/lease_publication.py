"""Translate an original core Path publication into a deadline-preserving request."""
import copy,json,sys,time
from pathlib import Path
from std_msgs.msg import String
ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'src/interfaces/motion-lease'))
from contract import make_request,shape,SCHEMA
class LeasePublisher:
    def __init__(self,app,ctx):self.app=app;self.ctx=ctx;self.seq=0;self.cache={};self.last=None;self.stopped=False
    def publish(self,path):
        app=self.app;ref=app._publication_reference;now=time.monotonic_ns();sim_ns=round(app.clock*1e9)
        if ref is not None and len(path.poses)>=2:
            key=(ref['sessionId'],ref['sequence'])
            if key in self.cache:req=self.cache[key]
            else:
                self.seq+=1
                points=[]
                import math
                for p in path.poses:
                    q=p.pose.orientation;points.append([p.pose.position.x,p.pose.position.y,2*math.atan2(q.z,q.w)])
                try:req=make_request(self.ctx,self.seq,ref,points,sim_ns,now)
                except ValueError:return
                if len(self.cache)>=256:raise RuntimeError('New context required after256 references')
                self.cache[key]=copy.deepcopy(req)
            self.last=req
        else:
            if self.last is None:return
            self.seq+=1;stop=bool(app.last_view and app.last_view['state']=='HOLD') or getattr(app,'_closing',False)
            req=shape(dict(schema=SCHEMA,context=self.ctx,id=f"{self.ctx['bootId']}/{self.seq}",seq=self.seq,action='STOP' if stop else 'REVOKE',
                issuedSimNs=sim_ns,expiresSimNs=sim_ns+150_000_000,sourceSimNs=sim_ns,issuedMonoNs=now,expiresMonoNs=now+150_000_000,
                referenceIdentity=self.last['referenceIdentity'],path=[]))
            self.last=None
        app.request_pub.publish(String(data=json.dumps(req)));app.request_log.write(json.dumps(dict(sentMonoNs=now,request=req))+'\n');app.request_log.flush()
