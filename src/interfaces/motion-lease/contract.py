"""Versioned same-host lease contract. No ROS, simulator, model or truth imports."""
import copy,hashlib,json,math
MAX_LEASE_NS=150_000_000
MAX_SOURCE_AGE_NS=200_000_000
SCHEMA='cameraman.motion-request/1'
CONTEXT_KEYS={'sessionId','epoch','bootId'}
REQUEST_KEYS={'schema','context','id','seq','action','issuedSimNs','expiresSimNs','sourceSimNs','issuedMonoNs','expiresMonoNs','referenceIdentity','path'}
def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)
def digest(value):return hashlib.sha256(canonical(value).encode()).hexdigest()
def context(value):
    if not isinstance(value,dict) or set(value)!=CONTEXT_KEYS:raise ValueError('CONTEXT_SHAPE')
    if type(value['epoch']) is not int or value['epoch']<1:raise ValueError('CONTEXT_EPOCH')
    if any(not isinstance(value[k],str) or not 0<len(value[k])<=128 for k in ['sessionId','bootId']):raise ValueError('CONTEXT_ID')
    return copy.deepcopy(value)
def shape(request):
    if not isinstance(request,dict) or set(request)!=REQUEST_KEYS or request['schema']!=SCHEMA:raise ValueError('REQUEST_SHAPE')
    context(request['context'])
    if not isinstance(request['id'],str) or not 0<len(request['id'])<=192:raise ValueError('REQUEST_ID')
    if type(request['seq']) is not int or request['seq']<1:raise ValueError('REQUEST_SEQ')
    if request['action'] not in ['FOLLOW','STOP','REVOKE']:raise ValueError('REQUEST_ACTION')
    for k in ['issuedSimNs','expiresSimNs','sourceSimNs','issuedMonoNs','expiresMonoNs']:
        if type(request[k]) is not int or not 0<=request[k]<2**53:raise ValueError('REQUEST_CLOCK')
    if not 0<request['expiresSimNs']-request['issuedSimNs']<=MAX_LEASE_NS:raise ValueError('SIM_TTL')
    if not 0<request['expiresMonoNs']-request['issuedMonoNs']<=MAX_LEASE_NS:raise ValueError('STEADY_TTL')
    if not request['sourceSimNs']<=request['issuedSimNs']<request['expiresSimNs']<=request['sourceSimNs']+MAX_SOURCE_AGE_NS:raise ValueError('SOURCE_TTL')
    ident=request['referenceIdentity']
    if not isinstance(ident,dict) or set(ident)!={'sessionId','sequence','issuedAt'} or not isinstance(ident['sessionId'],str) or type(ident['sequence']) is not int or not isinstance(ident['issuedAt'],(int,float)) or not math.isfinite(ident['issuedAt']):raise ValueError('REFERENCE_IDENTITY')
    path=request['path']
    if not isinstance(path,list) or len(path)>256 or request['action']=='FOLLOW' and len(path)<2:raise ValueError('PATH_SIZE')
    if any(not isinstance(p,list) or len(p)!=3 or any(not isinstance(v,(int,float)) or not math.isfinite(v) for v in p) for p in path):raise ValueError('PATH_VALUE')
    return request
def fresh(request,sim_ns,mono_ns):
    return request['issuedSimNs']<=sim_ns+50_000_000 and request['sourceSimNs']<=sim_ns+50_000_000 and sim_ns<request['expiresSimNs'] and request['issuedMonoNs']<=mono_ns and mono_ns<request['expiresMonoNs']
def make_request(ctx,seq,reference,path,sim_ns,mono_ns,stop=False):
    remaining=min(MAX_LEASE_NS,round(reference['validUntil']*1e9)-sim_ns)
    if remaining<=0:raise ValueError('SOURCE_ALREADY_EXPIRED')
    return shape(dict(schema=SCHEMA,context=context(ctx),id=f"{ctx['bootId']}/{seq}",seq=seq,action='STOP' if stop else 'FOLLOW',
        issuedSimNs=round(reference['issuedAt']*1e9),expiresSimNs=round(reference['validUntil']*1e9),sourceSimNs=round(reference['sourceTime']*1e9),
        issuedMonoNs=mono_ns,expiresMonoNs=mono_ns+remaining,
        referenceIdentity={k:reference[k] for k in ['sessionId','sequence','issuedAt']},path=copy.deepcopy(path)))

class LeaseAuthority:
    def __init__(self,ctx):self.reset(ctx)
    def reset(self,ctx):
        self.context=context(ctx);self.high_seq=0;self.last_issued=-1;self.ledger={};self.active=None;self.last=None;self.stopped=False;self.clock_fault=False;self.last_sim=-1
    def observe_clock(self,sim_ns):
        if sim_ns<self.last_sim:self.clock_fault=True;self.active=None;self.stopped=True
        self.last_sim=max(sim_ns,self.last_sim)
    def receive(self,request,sim_ns,mono_ns):
        self.observe_clock(sim_ns)
        try:shape(request)
        except (ValueError,TypeError,KeyError) as e:return dict(status='REJECTED',reason=str(e))
        if request['context']!=self.context:return dict(status='REJECTED',reason='CONTEXT_MISMATCH')
        key=request['id'];sha=digest(request)
        if key in self.ledger:
            if self.ledger[key]!=sha:
                if self.active and self.active['id']==key:self.active=None
                return dict(status='REJECTED',reason='ID_MUTATION')
            return dict(status='DUPLICATE',reason='NO_RENEWAL')
        if request['seq']<=self.high_seq:return dict(status='REJECTED',reason='OLD_SEQUENCE')
        if request['issuedSimNs']<self.last_issued or request['issuedSimNs']==self.last_issued and request['action']=='FOLLOW':return dict(status='REJECTED',reason='OLD_ISSUE_TIME')
        if len(self.ledger)>=512:return dict(status='REJECTED',reason='LEDGER_FULL_NEW_CONTEXT_REQUIRED')
        if self.stopped and request['action']=='FOLLOW':return dict(status='REJECTED',reason='NEW_CONTEXT_REQUIRED')
        if request['action']=='FOLLOW' and not fresh(request,sim_ns,mono_ns):return dict(status='REJECTED',reason='EXPIRED_OR_FUTURE')
        self.high_seq=request['seq'];self.last_issued=request['issuedSimNs'];self.ledger[key]=sha;self.last=copy.deepcopy(request)
        if request['action'] in ['STOP','REVOKE']:
            self.active=None;self.stopped=request['action']=='STOP';return dict(status='REVOKED',reason='OPERATOR_STOP' if self.stopped else 'REFERENCE_WITHDRAWN')
        self.active=copy.deepcopy(request);return dict(status='ACCEPTED',reason='VALID_ORIGINAL_LEASE')
    def current(self,sim_ns,mono_ns):
        self.observe_clock(sim_ns)
        if self.active and not fresh(self.active,sim_ns,mono_ns):self.active=None
        return self.active

class CommandGate:
    """Independent final SDK-side state, not a timer in the upper application."""
    def __init__(self,ctx):self.reset(ctx)
    def reset(self,ctx):
        self.authority=LeaseAuthority(ctx);self.command_seq=0;self.command=None;self.last_request=None;self.reason='NO_PERMIT';self.rejected=0
    def receive(self,row,sim_ns,mono_ns):
        try:
            if set(row)!={'schema','context','commandSeq','lease','leaseSHA','v','w','reason','revokeRequest'} or row['schema']!='cameraman.motion-permit/1':raise ValueError('PERMIT_SHAPE')
            if row['context']!=self.authority.context:raise ValueError('CONTEXT_MISMATCH')
            if type(row['commandSeq']) is not int or row['commandSeq']<=self.command_seq:raise ValueError('OLD_COMMAND_SEQUENCE')
            v,w=row['v'],row['w']
            if any(not isinstance(x,(int,float)) or not math.isfinite(x) for x in [v,w]) or abs(v)>.200001 or abs(w)>.350001:raise ValueError('COMMAND_LIMIT')
            req=row['lease']
            if req is None:
                if v!=0 or w!=0:raise ValueError('NO_AUTHORITY_FOR_MOTION')
                revoked=row['revokeRequest']
                if revoked is not None:
                    shape(revoked)
                    if revoked['context']!=self.authority.context:raise ValueError('REVOKE_CONTEXT')
                    if revoked['seq']>=self.authority.high_seq:
                        sha=digest(revoked);known=self.authority.ledger.get(revoked['id'])
                        if known is not None and known!=sha:raise ValueError('REVOKE_ID_MUTATION')
                        self.authority.high_seq=revoked['seq'];self.authority.last_issued=max(self.authority.last_issued,revoked['issuedSimNs']);self.authority.ledger[revoked['id']]=sha
                        self.last_request=copy.deepcopy(revoked)
                        if revoked['action']=='STOP':self.authority.stopped=True
                self.command_seq=row['commandSeq'];self.command=None;self.authority.active=None;self.reason=row['reason'];return True
            shape(req)
            if digest(req)!=row['leaseSHA'] or not fresh(req,sim_ns,mono_ns):raise ValueError('PERMIT_EXPIRED_OR_HASH')
            verdict=self.authority.receive(req,sim_ns,mono_ns)
            if verdict['status'] not in ['ACCEPTED','DUPLICATE']:raise ValueError(verdict['reason'])
            if self.authority.current(sim_ns,mono_ns) is None:raise ValueError('INACTIVE_OR_REPLAYED_LEASE')
            self.command_seq=row['commandSeq'];self.command=copy.deepcopy(row);self.last_request=copy.deepcopy(req);self.reason='PERMIT_VALID';return True
        except (ValueError,KeyError,TypeError) as e:self.rejected+=1;self.reason=str(e);return False
    def output(self,sim_ns,mono_ns,state_valid=True):
        if not state_valid:self.reason='SDK_STATE_INVALID';return 0.,0.
        if self.authority.current(sim_ns,mono_ns) is None:self.command=None;self.reason='LEASE_EXPIRED_OR_REVOKED';return 0.,0.
        if not self.command:self.reason='NO_PERMIT';return 0.,0.
        return self.command['v'],self.command['w']

class StopObserver:
    def __init__(self):self.last_seq=-1;self.last_mono=None;self.start_sim=None;self.start_mono=None;self.confirmed=False
    def update(self,state,sim_ns,mono_ns):
        valid=bool(state and state.get('valid') and state['seq']>self.last_seq and 0<=sim_ns-state['simNs']<=100_000_000 and 0<=mono_ns-state['monoNs']<=250_000_000)
        if not valid:
            if not state or not state.get('valid') or not 0<=sim_ns-state.get('simNs',0)<=100_000_000 or not 0<=mono_ns-state.get('monoNs',0)<=250_000_000:self.start_sim=self.start_mono=None;self.confirmed=False
            return self.confirmed
        if self.last_mono is not None and state['monoNs']-self.last_mono>250_000_000:self.start_sim=self.start_mono=None;self.confirmed=False
        self.last_seq=state['seq'];self.last_mono=state['monoNs']
        quiet=all(math.isfinite(state[k]) for k in ['v','lateralV','yawRate']) and abs(state['v'])<=.025 and abs(state['lateralV'])<=.025 and abs(state['yawRate'])<=.05
        if not quiet:self.start_sim=self.start_mono=None;self.confirmed=False;return False
        if self.start_sim is None:self.start_sim=state['simNs'];self.start_mono=state['monoNs']
        self.confirmed=state['simNs']-self.start_sim>=500_000_000 and state['monoNs']-self.start_mono>=500_000_000
        return self.confirmed
