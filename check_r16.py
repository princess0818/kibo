"""Synthetic response checks only. No flight logs required."""
import math

from src.R16 import krpc_strategy as m
from types import SimpleNamespace as N
C=m.Mission
assert C.departing((0,.04),.5,.10,1.5)
assert not C.departing((0,.11),.5,.10,1.5)
assert C.needs_brake((0,.06),.6,.08,.18,.44)
assert not C.needs_brake((0,.06),.6,.08,.18,1.8)
for mode in ('normal','frozen','drift'):
 h=object.__new__(C)
 t=0.; x=1.;v=w=a=0.;f=g=[0.]*3
 def nav():return m.Nav(t,[x,.09 if mode=='drift' and t>2 else 0.,.7],[0,0,math.sin(a/2),math.cos(a/2)],abs(v),abs(w))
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
 h.mode=(0,10);h.idle_mode=lambda:True;h.thrust=N(get_num_connections=lambda:1)
 h.sync_disabled=False;h.planner=m.TspRoutePlanner();h.watch_home=([1,0,.7],[0,0,0,1])
 ok=h.paired(nav(),([2.5,0,.7],[0,0,math.sin(.8),math.cos(.8)]),30,'mock')
 print(mode,ok,t,x,a)
 assert ok==(mode=='normal') and not any(f+g)

for mode in ('quiet','moving','stale'):
 t=0.;h.return_now=False
 h.pause=lambda dt:globals().update(t=t+dt)
 h.nav=lambda:N(t=0. if mode=='stale' else t,speed=.07 if mode=='moving' else 0.,spin=0.)
 m.rospy.logwarn=lambda *args:None
 assert bool(h.confirm_stop('test'))==(mode=='quiet')
 print(mode,t,h.return_now)
