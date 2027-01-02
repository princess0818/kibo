"""Synthetic response checks only. No flight logs required."""
import math

from src.R20 import krpc_strategy as m
from types import SimpleNamespace as N
C=m.Mission
assert C.departing((0,.04),.5,.10,1.5)
assert not C.departing((0,.11),.5,.10,1.5)
assert C.needs_brake((0,.06),.6,.08,.18,.44)
assert not C.needs_brake((0,.06),.6,.08,.18,1.8)
h=object.__new__(C)
m.clock=lambda:t;h.check=lambda:None;h.left=lambda:200.;m.rospy=N(loginfo=lambda *a:None)
for mode in ('quiet','moving','stale'):
 t=0.;h.return_now=False
 h.pause=lambda dt:globals().update(t=t+dt)
 h.nav=lambda:N(t=0. if mode=='stale' else t,speed=.07 if mode=='moving' else 0.,spin=0.)
 m.rospy.logwarn=lambda *args:None
 assert bool(h.confirm_stop('test'))==(mode=='quiet')
 print(mode,t,h.return_now)

# Exercise real move/return decisions with a cancelled main leg.
for case in ('budget','fault','pending','retry'):
 h=object.__new__(C)
 h.active=None
 h.mode=None
 h.return_now=False
 h.stop_pending=case=='pending'
 h.budget_cancel=False
 h.watch_home=None if h.stop_pending else ([1,0,.7],[0,0,0,1])
 h.home_cp={}
 h.planner=N(cost=lambda *a:10.,goal_pose=lambda *a:h.watch_home)
 h.left=lambda:20. if case=='budget' else 180.
 sample=N(p=[1.,0.,.7],q=[0.,0.,0.,1.],speed=0.,spin=0.)
 h.wait_nav=lambda:sample
 events=[]
 def brake(label):
  events.append('stop')
  return None if case=='pending' else sample
 def move_once(target,label,reserve,**kw):
  events.append(label)
  if kw.get('learn'):
   h.line_fault=case=='fault'
   h.budget_cancel=case=='budget'
   return False
  return True
 h.brake=brake
 h.move_once=move_once

 def confirm(label):
  events.append('verify')
  return sample
 h.confirm_stop=confirm
 target=([2.,0.,.7],sample.q)
 ok=h.move(target,'test',19.,0.)
 if case=='budget':assert events==['test','stop'] and h.return_now and not ok
 if case=='pending':assert events==['stop'] and not ok
 if case=='fault':assert events==['test','stop'] and h.return_now and not ok
 if case=='retry':assert events==['test','stop','test retry']
 print(case,events)

m.CtlCommandGoal=N
m.CtlStatusType=type('Status',(N,),dict(STOP_MOVING=20))
m.CtlCommandResult=N(TERMINATE_SUCCESS=0)
for states in ([sample],[None,sample],[None,None]):
 h=object.__new__(C)
 h.left=lambda:100.
 calls=[]
 h.action=lambda *args:calls.append(args[2])
 h.command=object()
 seq=iter(states)
 h.confirm_stop=lambda label:next(seq)
 assert h.brake('leg') is states[-1] and len(calls)==len(states)
print('stop verification passed')


assert C.lost_progress(2,.3,.46,.06,.03)
assert C.lost_progress(5,.5,.51,.06,.05)
assert not C.lost_progress(11,.5,.51,.001,.2)
assert not C.lost_progress(21,.05,.06,.001,.2)
for delay,scale,expected in [(5.,.25,True),(40.,.25,False),(10.,1.,False),(40.,0.,False)]:
 t=0.
 def tick(dt):
  global t
  t+=dt
  return t>=delay
 ticket=N(done=N(wait=tick,is_set=lambda:t>=delay),confirmed=True)
 assert C.await_cancel(ticket,lambda:t*scale,lambda:t)==expected
print('progress and cancellation clocks passed')

import threading
m.rospy.is_shutdown=lambda:False
m.rospy.logerr=lambda *args:None
m.rospy.loginfo=lambda *args:None
for state in ('active','halt','unstable','ready','finished'):
 h=object.__new__(C)
 h.active=object() if state=='active' else None
 h.halt=threading.Event()
 if state=='halt':h.halt.set()
 h.left=lambda:100.
 h.home_cp={'checkpoint_id':12}
 h.planner=N(goal_pose=lambda *a:target,cost=lambda *a:10.)
 h.accepted={1};h.total_count=10
 def fail():
  h.recovery_allowed=state!='finished'
  raise m.Interrupted('simulated')
 h.fly=fail
 events=[]
 h.brake=lambda label:events.append('stop') or (None if state=='unstable' else sample)
 h.visit=lambda *a:events.append('goal') or True
 h.report=lambda *a:events.append('report')
 try:h.run()
 except m.Interrupted:assert state!='ready'
 assert events==({'ready':['stop','goal','report'],'unstable':['stop']}.get(state,[]))
print('Emergency interlocks passed')

for state in ('large','small','moving'):
 h=object.__new__(C)
 h.watch_home=target;h.return_now=False;h.stop_pending=False;h.left=lambda:160.
 h.planner=N(cost=lambda *a:20.)
 seq=iter([sample,N(p=target[0],q=sample.q,speed=.08 if state=='moving' else 0.,spin=0.)])
 h.wait_nav=lambda:next(seq)
 events=[]
 h.move_once=lambda dest,label,*a,**kw:events.append(label) or True
 h.brake=lambda label:events.append('brake') or None
 result=h.move((target[0],sample.q if state=='small' else [0.,0.,1.,0.]),'test',10.,0.)
 assert events=={'large':['test translation','test alignment'],'small':['test'],'moving':['test translation','brake']}[state],events
 assert result==(state!='moving')
print('Turn separation passed')
