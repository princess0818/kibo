"""Synthetic response checks only. No flight logs required."""
import math

from src.R17 import krpc_strategy as m
from types import SimpleNamespace as N
C=m.Mission
assert C.departing((0,.04),.5,.10,1.5)
assert not C.departing((0,.11),.5,.10,1.5)
assert C.needs_brake((0,.06),.6,.08,.18,.44)
assert not C.needs_brake((0,.06),.6,.08,.18,1.8)
for mode in ('normal','frozen','drift','small'):
 h=object.__new__(C)
 t=0.; x=1.;v=w=a=0.;f=g=[0.]*3
 def nav():return m.Nav(t,[x,.09 if mode=='drift' and t>2 else 0.,.7],[0,0,math.sin(a/2),math.cos(a/2)],abs(v),abs(w),[v,0.,0.],[0.,0.,w])
 def push(F,G):
  global f,g
  f=m.M.quat_rotate_vec(nav().q,F);g=G
 def pause(dt):
  global t,x,v,a,w
  t+=dt
  if mode=='frozen':return
  v+=dt*f[0]/3.5;x+=dt*v;w+=dt*g[2]/.019;a+=dt*w
 m.clock=lambda:t;m.rospy=N(loginfo=lambda *a:None)
 h.left=lambda:250-t;h.nav=nav;h.push=push;h.pause=pause;h.check=lambda:None
 h.mode=(0,0);h.idle_mode=lambda:True;h.thrust=N(get_num_connections=lambda:2);h.acquire=lambda *a:True
 h.sync_disabled=False;h.planner=m.TspRoutePlanner();h.watch_home=([1,0,.7],[0,0,0,1])
 half=.18 if mode=='small' else .8
 ok=h.paired(nav(),([3.8 if mode=='small' else 2.5,0,.7],[0,0,math.sin(half),math.cos(half)]),30,'mock')
 print(mode,ok,t,x,a)
 assert ok==(mode in ('normal','small')) and not any(f+g)

for mode in ('quiet','moving','stale'):
 t=0.;h.return_now=False
 h.pause=lambda dt:globals().update(t=t+dt)
 h.nav=lambda:N(t=0. if mode=='stale' else t,speed=.07 if mode=='moving' else 0.,spin=0.)
 m.rospy.logwarn=lambda *args:None
 assert bool(h.confirm_stop('test'))==(mode=='quiet')
 print(mode,t,h.return_now)

# Exercise real move/return decisions with a cancelled main leg.
for case in ('budget','fault','pending','paired'):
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
 h.paired=lambda *a: True if case=='paired' else None
 def confirm(label):
  events.append('verify')
  return sample
 h.confirm_stop=confirm
 target=([2.,0.,.7],sample.q)
 ok=h.move(target,'test',19.,0.)
 if case=='budget':assert events==['test','stop'] and h.return_now and not ok
 if case=='pending':assert events==['stop'] and not ok
 if case=='fault':assert events==['test','stop','test straight'] and h.return_now and not ok
 if case=='paired':assert events==['stop','stop','test','stop','test retry']
 print(case,events)

h=object.__new__(C)
h.active=None
h.mode=(t,10)
assert not h.idle_mode()
h.mode=(t,0)
assert h.idle_mode()
h.active=object()
assert not h.idle_mode()
h.active=None
h.mode=(t-1.,0)
assert not h.idle_mode()
print('Control mode interlocks passed')

# Simulate the controller still publishing after a successful action reply.
m.CtlCommandGoal=N
class Status(N):
 STAND_BY=0
m.CtlStatusType=Status
m.CtlCommandResult=N(TERMINATE_SUCCESS=0)
for case in ('accepted','busy','rejected','stale','controller_active','wrong_mode'):
 h=object.__new__(C)
 t=5.
 h.mode=(t,10)
 h.mode_since=4.
 h.last_output=t
 h.active=object() if case=='busy' else None
 h.sync_disabled=False
 h.check=lambda:None
 h.left=lambda:180.
 calls=[]
 def reply(client,request,*args):
  calls.append(request.type.type)
  return N(type=4 if case=='rejected' else 0)
 h.command=object()
 h.action=reply
 def tick(dt):
  global t
  t+=dt
  if case!='stale':h._mode(N(type=N(type=10 if case=='wrong_mode' else 0)))
  if case=='controller_active':h._output(None)
 h.pause=tick
 result=h.acquire('test',40.)
 assert calls==([] if case=='busy' else [0])
 assert (result is True)==(case=='accepted')
 print('standby',case,result)
