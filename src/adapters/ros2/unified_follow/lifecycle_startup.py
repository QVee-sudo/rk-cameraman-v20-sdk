"""One owner for bounded lifecycle transitions in functional lockstep mode.

Every transition is reconciled with GetState, including lost replies. Steady
timeouts supervise transport only; they never synthesize a lifecycle state.
"""
import time


class LifecycleStartup:
    def __init__(self,node,names,record,*,get_type=None,change_type=None,timeout=3.,attempts=3):
        if get_type is None:
            from lifecycle_msgs.srv import GetState,ChangeState
            get_type,change_type=GetState,ChangeState
        self.get_type=get_type;self.change_type=change_type;self.record=record
        self.clients={n:(node.create_client(get_type,'/'+n+'/get_state'),node.create_client(change_type,'/'+n+'/change_state')) for n in names}
        self.steps=[(n,1,2) for n in names]+[(n,3,3) for n in names]
        self.index=0;self.future=None;self.operation=None;self.started=0.;self.states={};self.counts={};self.read_failures=0;self.timeout=timeout;self.attempts=attempts;self.step_started=None;self.next_read=0.

    @property
    def active(self):return self.index==len(self.steps)

    def tick(self,now=None):
        now=time.monotonic() if now is None else now
        if self.active:return
        if self.step_started is None:self.step_started=now
        if now-self.step_started>self.timeout*self.attempts*2:raise TimeoutError('LIFECYCLE_TRANSITION_NOT_SETTLED')
        if now<self.next_read:return
        name,transition,target=self.steps[self.index]
        if self.future is not None:
            if not self.future.done():
                if now-self.started<self.timeout:return
                self.future.cancel();self.record(dict(event='timeout',node=name,operation=self.operation,transition=transition));self.future=None
                self.read_failures+=self.operation=='get'
                if self.read_failures>=self.attempts:raise TimeoutError('LIFECYCLE_STATE_UNAVAILABLE:'+name)
                self.operation='get'
                return
            response=self.future.result();operation=self.operation;self.future=None
            if operation=='change':
                self.record(dict(event='transition_reply',node=name,transition=transition,success=bool(response and response.success)))
                # A reply, or a lost reply, never substitutes for state readback.
                self.operation='get'
            else:
                self.read_failures=0;state=response.current_state.id if response else None;self.states[name]=state
                self.record(dict(event='state',node=name,state=state,expected=target))
                if state==target or (target==2 and state==3):self.index+=1;self.operation=None;self.step_started=None;return
                if state in (10,13):self.operation='get';self.next_read=now+.1;return
                expected=1 if transition==1 else 2
                if state!=expected:raise RuntimeError('LIFECYCLE_UNEXPECTED_STATE:'+name+':'+str(state))
                self.operation='change'
        operation=self.operation or 'get';client=self.clients[name][operation=='change']
        if not client.service_is_ready():return
        if operation=='change':
            count=self.counts.get(self.index,0)
            if count>=self.attempts:raise TimeoutError('LIFECYCLE_TRANSITION_NOT_APPLIED:'+name)
            request=self.change_type.Request();request.transition.id=transition;self.counts[self.index]=count+1
        else:request=self.get_type.Request()
        self.operation=operation;self.started=now;self.future=client.call_async(request)
        self.record(dict(event='request',node=name,operation=operation,transition=transition if operation=='change' else None))

    def close(self,node):
        if self.future is not None and not self.future.done():self.future.cancel()
        for pair in self.clients.values():
            for client in pair:node.destroy_client(client)
