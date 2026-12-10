"""Asynchronous reference handoff. No path math and no deadline renewal."""
import copy
from ros_time_policy import ReferenceAuthority,valid_reference

class HandoffAuthority:
    def __init__(self,ctx,cfg):
        if cfg.get('timing_mode')!='ros_time':raise ValueError('ROS_TIME_HANDOFF_ONLY')
        self.ctx=ctx;self.cfg=cfg;self.validator=ReferenceAuthority(ctx,cfg)
        self.offers={};self._active=None;self.committed_high=0;self.events=[]
    @property
    def active(self):return self._active
    @active.setter
    def active(self,value):
        self._active=value
        if value is None:self.offers.clear()
    @property
    def pending(self):return self.validator.active
    def clock(self,sim):
        self.validator.clock(sim)
        self.validator.current(sim,0)
        if self.validator.stopped:self._active=None;self.offers.clear()
    def receive(self,r,sim,wall):
        self.clock(sim);verdict=self.validator.receive(r,sim,wall)
        if verdict=='ACCEPTED':
            self.offers[r['id']]=copy.deepcopy(r)
            for key in list(self.offers):
                if not valid_reference(self.offers[key],self.ctx,self.cfg,sim,wall):self.offers.pop(key)
            while len(self.offers)>64:
                oldest=min(self.offers,key=lambda k:self.offers[k]['sequence'])
                if self._active and oldest==self._active['id']:
                    others=[k for k in self.offers if k!=oldest]
                    if not others:break
                    oldest=min(others,key=lambda k:self.offers[k]['sequence'])
                self.offers.pop(oldest)
        elif verdict in ('STOP','REVOKED','REJECTED_ID_MUTATION','REJECTED_LEDGER_BOUND'):
            self._active=None;self.offers.clear();self.committed_high=self.validator.high
        return verdict
    def bind(self,request_id,reference_stamp,sim,wall):
        self.clock(sim);r=self.offers.get(request_id)
        if self.validator.stopped or r is None or r['issued_sim']!=reference_stamp or reference_stamp>sim or r['sequence']<self.committed_high or not valid_reference(r,self.ctx,self.cfg,sim,wall):return False
        if self._active is None or self._active['id']!=r['id']:
            self.events.append(dict(kind='COMMIT',rosTime=sim,oldId=self._active['id'] if self._active else '',newId=r['id'],originalExpires=r['expires_sim']))
        self._active=copy.deepcopy(r);self.committed_high=r['sequence'];return True
    def current(self,sim,wall):
        self.clock(sim)
        if self._active and not valid_reference(self._active,self.ctx,self.cfg,sim,wall):
            self.events.append(dict(kind='EXPIRED',rosTime=sim,id=self._active['id']));self._active=None
        return self._active

def candidate_decision(*,controller_active,reference_active,qualified_order,output,filtered,safety_state):
    """WAIT emits no new sample; WITHDRAW is an immediate zero, not a renewal."""
    if not controller_active or not reference_active:return 'WITHDRAW'
    if qualified_order:return 'QUALIFIED'
    unsafe=safety_state not in ('READY','REFERENCE_LIMIT_PENDING')
    if unsafe or tuple(filtered)==(0.,0.):return 'WITHDRAW'
    return 'WAIT'
