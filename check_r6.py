import json,re,ast
from pathlib import Path
from types import SimpleNamespace as NS
from src.R6 import krpc_strategy as m
ast.parse(Path('src/R6/krpc_strategy.py').read_bytes(),feature_version=(3,6))
p=Path('runs/r5-hard')
s=(p/'user_program_output.log').read_text(encoding='utf8')
def cp(k):
 x,q=map(json.loads,re.search('CP '+str(k)+r' center=(\[.*?\]) aim=(\[.*?\])',s).groups())
 return dict(checkpoint_id=k,position=x,aim_quat=q,ref_quat=q,marker_pos=m.KNOWN_AR_MARKERS[k]['position'],requires_attitude=True,is_goal=k==12,score_bands=[(.1,3)],centering_bands=[(10,3)],roll_bands=[(10,3)])
def replay(cancel=True,approved=True,active=None,limit=57.07):
 a=object.__new__(m.Mission)
 a.planner=m.TspRoutePlanner();a.planner.linear=1.15;a.planner.angular=1.1
 a.home_cp=cp(12);a.active=active;a.judge=object();a.check=lambda:None
 m.rospy=NS(loginfo=lambda *args:None);m.CheckpointPassedGoal=NS
 rows=json.loads((p/'nav.json').read_text())
 now=[rows[0][0]]
 m.clock=lambda:now[0]
 a.nav=lambda:m.Nav(*min(rows,key=lambda x:abs(x[0]-now[0])))
 a.wait_nav=a.nav
 a.left=lambda:limit-(now[0]-rows[0][0])
 a.pause=lambda seconds:now.__setitem__(0,now[0]+seconds)
 def move(*args):
  a.budget_cancel=cancel
  return False
 a.move=move
 calls=[]
 def judge(client,goal,label,timeout,reserve):
  calls.append(goal.checkpoint_id)
  return NS(success=approved)
 a.action=judge
 target=tuple(map(json.loads,re.search(r'CP04 target=(\[.*?\]) xyzw=(\[.*?\])',s).groups()))
 return a.visit(cp(4),target,-51.7,55.56),calls
assert replay()==(True,[4])
assert replay(approved=False)==(False,[4])
assert replay(cancel=False)==(False,[])
assert replay(active=True)==(False,[])
assert replay(limit=54)==(False,[])
print('CP04 navigation replay and negative cases passed')
