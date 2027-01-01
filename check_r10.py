"""Offline routing regression. Assumes successful checks and synthetic leg durations."""
from types import SimpleNamespace as N
from pathlib import Path
import json
from src.R10 import krpc_strategy as m
from src.R9 import krpc_strategy as old

def cp(k):
 x,q=points[k]
 return dict(checkpoint_id=k,position=x,aim_quat=q,ref_quat=q,marker_pos=m.KNOWN_AR_MARKERS[k]['position'],requires_attitude=True,is_goal=k==12,score_bands=[(.1,3),(.2,2)],centering_bands=[(10,3),(20,2)],roll_bands=[(10,3),(20,2)])

def test(mod,f):
 now=[3];mod.clock=lambda:now[0];mod.rospy=N(loginfo=lambda *a:None,logwarn=lambda *a:None)
 h=object.__new__(mod.Mission);h.start=None;h.service=lambda *a:None;h.check=lambda:None
 h.planner=mod.TspRoutePlanner();h.get_data=lambda:dict(checkpoints=[cp(k) for k in ids],goalpoint_id=12)
 x,q=case['start']
 nav=N(p=x,q=q);h.wait_nav=lambda **kw:nav
 seen=[]
 def visit(c,t,slack,reserve,retry):
  assert mod.inside(t[0])
  dt=h.planner.cost((nav.p,nav.q),t)*f
  now[0]+=dt+1.3
  h.planner.observe(nav.p,nav.q,t,dt)
  nav.p,nav.q=t;seen.append(c['checkpoint_id'])
  return True
 h.visit=visit;h.report=lambda *a:None
 h.run()
 assert seen[-1]==12 and len(seen)==len(set(seen))
 return len(seen),round(h.left(),1)

for index,case in enumerate(json.loads(Path('runs/r10-planning.json').read_text())):
 points={k:(x,q) for k,x,q in case['points']}
 ids=list(points)
 for factor,expected in zip((.96,1.,1.02),case['expected']):
  got=[list(test(module,factor)) for module in (old,m)]
  assert got==expected and got[1][1]>0,(index,factor,got,expected)
 if index>=9:
  planner=m.TspRoutePlanner()
  planner.dense=True
  for seconds,counts in [(300,[9,9,8]),(240,[7,7,6]),(40,[1,1,1])]:
   order,targets,legs=planner.score_plan(case['start'],[cp(k) for k in ids],12,seconds,0,10,None)
   assert order[-1]['is_goal'] and len(order)==counts[index-9]
print('36 paired scenarios and 9 budget cases passed')
