"""ROS-independent version2 hierarchy: source -> reference -> short execution permit."""
import copy,hashlib,json,math
from clock_policy import uses_ros_time
import ros_time_policy
def digest(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def ns(ms):return round(ms*1e6)
def valid_reference(r,ctx,cfg,sim,wall):
 if uses_ros_time(cfg):return ros_time_policy.valid_reference(r,ctx,cfg,sim,wall)
 try:
  if r['context']!=ctx:return False
  if r['action'] not in [0,1,2] or type(r['sequence']) is not int or r['sequence']<1:return False
  if r['action']!=0:return True
  if not r['source_sim']<=r['issued_sim']<=sim+50_000_000 or not sim<r['expires_sim']:return False
  if not r['source_wall']<=r['issued_wall']<=wall<r['expires_wall']:return False
  if r['expires_sim']>min(r['source_sim']+ns(cfg['observation_sim_ms']),r['issued_sim']+ns(cfg['reference_sim_ms'])):return False
  if r['expires_wall']>min(r['source_wall']+ns(cfg['observation_wall_ms']),r['issued_wall']+ns(cfg['reference_wall_ms'])):return False
  if not 2<=len(r['path'])<=256 or any(len(p)!=3 or any(not math.isfinite(x) for x in p) for p in r['path']):return False
  if not 0<r['speed_limit']<=cfg['max_speed_m_s']+1e-8:return False
  if r['has_gimbal'] and (abs(r['gimbal'][0])>.350001 or abs(r['gimbal'][1])>.120001):return False
  return True
 except (KeyError,TypeError,ValueError):return False
class ReferenceAuthority:
 def __new__(cls,ctx,cfg):
  return ros_time_policy.ReferenceAuthority(ctx,cfg) if uses_ros_time(cfg) else super().__new__(cls)
 def __init__(self,ctx,cfg):self.ctx=ctx;self.cfg=cfg;self.active=None;self.last=None;self.high=0;self.ledger={};self.stopped=False;self.last_sim=-1
 def clock(self,sim):
  if sim<self.last_sim:self.active=None;self.stopped=True
  self.last_sim=max(sim,self.last_sim)
 def receive(self,r,sim,wall):
  self.clock(sim)
  if not valid_reference(r,self.ctx,self.cfg,sim,wall):return 'REJECTED_CONTEXT_OR_EXPIRY'
  sha=digest(r)
  if r['id'] in self.ledger:
   if self.ledger[r['id']]!=sha:self.active=None;return 'REJECTED_ID_MUTATION'
   return 'DUPLICATE_NO_RENEWAL'
  if r['sequence']<=self.high:return 'REJECTED_OLD_SEQUENCE'
  if self.stopped and r['action']==0:return 'REJECTED_NEW_CONTEXT_REQUIRED'
  if len(self.ledger)>=2048:self.active=None;self.stopped=True;return 'REJECTED_LEDGER_BOUND'
  self.high=r['sequence'];self.ledger[r['id']]=sha;self.last=copy.deepcopy(r)
  if r['action']!=0:self.active=None;self.stopped=r['action']==2;return 'STOP' if self.stopped else 'REVOKED'
  self.active=copy.deepcopy(r);return 'ACCEPTED'
 def current(self,sim,wall):
  self.clock(sim)
  if self.active and not valid_reference(self.active,self.ctx,self.cfg,sim,wall):self.active=None
  return self.active
class FinalGate:
 def __new__(cls,ctx,cfg):
  return ros_time_policy.FinalGate(ctx,cfg) if uses_ros_time(cfg) else super().__new__(cls)
 def __init__(self,ctx,cfg):self.authority=ReferenceAuthority(ctx,cfg);self.cfg=cfg;self.seq=0;self.permit=None;self.last=None;self.reason='NO_PERMIT'
 def receive(self,p,sim,wall):
  try:
   if p['context']!=self.authority.ctx or p['sequence']<=self.seq:return False
   self.seq=p['sequence']
   if p['reference'] is None:
    self.permit=None;self.authority.active=None;self.reason=p['reason'];return p['v']==0 and p['w']==0
   r=p['reference']
   if digest(r)!=p['reference_hash']:return False
   if r['action']!=0:
    self.authority.receive(r,sim,wall);self.last=r;self.permit=None;self.reason='REFERENCE_WITHDRAWN';return p['v']==0 and p['w']==0
   if p['expires_sim']>min(r['expires_sim'],p['issued_sim']+ns(self.cfg['execution_lease_ms'])):return False
   if p['expires_wall']>min(r['expires_wall'],p['issued_wall']+ns(self.cfg['execution_lease_ms'])):return False
   if not p['issued_wall']<=wall<p['expires_wall'] or not sim<p['expires_sim']:return False
   if not all(math.isfinite(x) for x in [p['v'],p['w']]) or abs(p['v'])>min(r['speed_limit'],self.cfg['max_speed_m_s'])+1e-8 or abs(p['w'])>self.cfg['max_yaw_rad_s']+1e-8:return False
   verdict=self.authority.receive(r,sim,wall)
   if verdict not in ['ACCEPTED','DUPLICATE_NO_RENEWAL'] or self.authority.current(sim,wall) is None:return False
   self.permit=copy.deepcopy(p);self.last=copy.deepcopy(r);self.reason=p['reason'];return True
  except (KeyError,TypeError,ValueError):return False
 def output(self,sim,wall,state_valid=True):
  p=self.permit;r=self.authority.current(sim,wall)
  if not state_valid or not p or not r or sim>=p['expires_sim'] or wall>=p['expires_wall']:
   self.reason='STATE_INVALID' if not state_valid else 'PERMIT_EXPIRED_OR_REVOKED';return 0.,0.,None
  self.reason=p['reason'];return p['v'],p['w'],r['gimbal'] if r['has_gimbal'] else None
class StopObserver:
 def __new__(cls,cfg):
  return ros_time_policy.StopObserver(cfg) if uses_ros_time(cfg) else super().__new__(cls)
 def __init__(self,cfg):self.cfg=cfg;self.last_seq=-1;self.start_sim=self.start_wall=None;self.confirmed=False
 def update(self,s,sim,wall):
  fresh=bool(s and s['valid'] and 0<=sim-s['sim']<=ns(self.cfg['state_sim_ms']) and 0<=wall-s['wall']<=ns(self.cfg['feedback_timeout_ms']))
  if not fresh:self.start_sim=self.start_wall=None;self.confirmed=False;return False
  if s['seq']<=self.last_seq:return self.confirmed
  self.last_seq=s['seq'];quiet=abs(s['v'])<=self.cfg['stop_speed_m_s'] and abs(s['lateral'])<=self.cfg['stop_speed_m_s'] and abs(s['yaw'])<=self.cfg['stop_yaw_rad_s']
  if not quiet:self.start_sim=self.start_wall=None;self.confirmed=False;return False
  if self.start_sim is None:self.start_sim=s['sim'];self.start_wall=s['wall']
  self.confirmed=sim-self.start_sim>=ns(self.cfg['stop_confirm_ms']) and wall-self.start_wall>=ns(self.cfg['stop_confirm_ms']);return self.confirmed
