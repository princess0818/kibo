from src.R21 import krpc_strategy as m
from types import SimpleNamespace as N
for k in ['recover','away','gap','approach']:
 g=m.FlightGuard()
 for i in range(30):
  t=i*.15
  err=.15+t*.09 if k!='recover' else .52-.06*t
  left=1+t*(.1 if k!='approach' else -.1)
  triggered=g.update(t+(1 if k=='gap' and i==15 else 0),err,left,.09,.1)
  if triggered:break
 if k!='gap':assert triggered==(k=='away')
g=m.FlightGuard()
for t in [0,.2,.2,2,2.2]:assert not g.update(t,t,t,.1,.1)
assert abs(g.distance-.04)<1e-6
m.CtlCommandGoal=N
m.CtlStatusType=type('Status',(N,),dict(STOP_MOVING=20))
m.CtlCommandResult=N(TERMINATE_SUCCESS=0)
for mode in ('ok','stale','moving','failed'):
 h=object.__new__(m.Mission)
 t=0.
 m.clock=lambda:t
 h.command=object()
 h.action=lambda *a:N(type=int(mode=='failed'))
 h.check=lambda:None
 h.left=lambda:80.
 h.nav=lambda:N(t=0. if mode=='stale' else t,speed=.05 if mode=='moving' else 0.,spin=0.)
 h.pause=lambda dt:globals().update(t=t+dt)
 try:
  h.emergency_stop('test')
  assert mode=='ok'
 except m.Interrupted:assert mode!='ok'
 assert h.return_now
print('guard and stop tests passed')
