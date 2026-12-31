from src.R2 import krpc_strategy as old
from src.R3 import krpc_strategy as r3
import re,json,math,ast,tarfile,io,copy,random
from pathlib import Path
for path in ['runs/normal/','runs/hard/']:
 prev=(old.DEFAULT_START_POS,old.DEFAULT_START_QUAT)
 planners=[m.TspRoutePlanner() for m in (old,r3)]
 errors=[[],[]]
 for l in open(path+'user_program_output.log'):
  if ' target=' in l:
   x,y=re.search(r'target=(\[.*?\]) xyzw=(\[.*?\])',l).groups()
   cur=json.loads(x),json.loads(y)
  if 'move code' in l:
   if prev and 'refine' not in l:
    dt=float(l.split('elapsed=')[1])
    for pl,err in zip(planners,errors):
     err.append(round(pl.cost(prev,cur)-dt,2))
     pl.observe(*prev,cur,dt)
   prev=cur
 for err in errors: print(path,err,sum(map(abs,err))/len(err))
assert r3.TspRoutePlanner.goal_only(40.69,35.61,28,33.7)
assert not r3.TspRoutePlanner.goal_only(75,35.61,28,33.7)
random.seed(20)
for count in (8,10,12):
 for rep in range(6):
  pl=r3.TspRoutePlanner();pl.dense=count>=10
  q=[0,0,0,1];p=[.55,0,.6];items=[]
  for i in range(count):
   x=[random.uniform(.7,6.5),random.uniform(-.4,.4),.8]
   z=random.uniform(-1,1)
   a=[0,0,math.sin(z),math.cos(z)]
   marker=r3.M.vec_add(x,r3.M.quat_rotate_vec(a,[.6,0,0]))
   items.append(dict(position=x,aim_quat=a,ref_quat=a,requires_attitude=True,is_goal=i==count-1,checkpoint_id=i+1,marker_pos=marker,score_bands=[(.09,3)],roll_bands=[(12,3)],centering_bands=[(7,3)]))
  order,targets,legs=pl.plan(p,q,items,count)
  assert order[-1]['is_goal'] and len(set(c['checkpoint_id'] for c in order))==count
  for cp,t in zip(order,targets):
   assert r3.evaluate(*t,cp).level==3 and r3.inside(t[0])
print('18 planner cases passed')

pl=r3.TspRoutePlanner()
a=([1,0,.5],q);b=([1.3,0,.5],q)
assert pl.fallback(a,b,items[:3],[a,a,b],40)[0]==items[1]
assert pl.fallback(a,b,items[:3],[a,a,b],4)[0]==items[2]
assert pl.fallback(a,b,items[:2],[a,b],40)[0]==items[1]
src=Path('src/R3/krpc_strategy.py').read_bytes()
ast.parse(src,feature_version=(3,6))
from types import SimpleNamespace as NS
from threading import Lock
r3.clock=lambda:10.
r3.rospy=NS(loginfo=lambda *a:None,logwarn=lambda *a:None)
m=object.__new__(r3.Mission)
m.sensors=Lock();m.calibration=True;m.vision_slow=False
seen=[]
m.camera=NS(available=True,detect_marker=lambda f,*a:seen.append(f))
m.frames=[(9.2,'old'),(9.85,'nearest'),(9.99,'latest')]
m.read_marker(items[0],NS(t=9.84))
assert seen==['nearest']
m.frames=[(9.1,'stale')]
m.read_marker(items[0],NS(t=9.84))
assert seen==['nearest']
for budget,expected in [(1000,10),(5,1)]:
 m.start=None;m.service=lambda *a:None;m.check=lambda:None
 m.get_data=lambda:dict(checkpoints=items[:9]+[items[-1]],goalpoint_id=12)
 m.planner=r3.TspRoutePlanner()
 m.left=lambda:budget
 m.wait_nav=lambda **kw:NS(p=p,q=q)
 visited=[]
 m.visit=lambda cp,*args:visited.append(cp['checkpoint_id']) or True
 m.report=lambda goal,passed,total:None
 m.run()
 assert len(set(visited))==expected and visited[-1]==12
print('mock flow and image checks passed')

from src.R4.krpc_strategy import Mission as R4Mission
turn = R4Mission.short_turn
assert turn(1, True, 22, 237, 40, 0, False)
assert turn(1, True, 21, 172, 60, 1, False)
for case in [(1,True,21,172,60,2,False),(1,True,21,172,60,0,True),
             (1,False,21,172,60,0,False),(2,True,21,172,60,0,False),
             (1,True,21,95,85,0,False),(1,True,21,70,20,0,False)]:
    assert not turn(*case)
print('R4 optional turn checks passed')
