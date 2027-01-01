import re,json,time,math
from pathlib import Path
from src.R4 import krpc_strategy as old
from src.R5 import krpc_strategy as new
for run in ['r3-hard','r4-hard']:
 s=Path('runs',run,'user_program_output.log').read_text(encoding='utf8')
 start=tuple(map(json.loads,re.search(r'start pose=(\[.*?\]) quat=(\[.*?\])',s).groups()))
 items=[]
 for k,p,q in re.findall(r'R3 CP (\d+) center=(\[.*?\]) aim=(\[.*?\])',s):
  k=int(k);p=json.loads(p);q=json.loads(q)
  marker=new.KNOWN_AR_MARKERS[k]['position']
  items.append(dict(position=p,aim_quat=q,ref_quat=q,requires_attitude=True,is_goal=k==12,checkpoint_id=k,marker_pos=marker,score_bands=[(.2,3)],roll_bands=[(10,3)],centering_bands=[(10,3)]))
 for mod in [old,new]:
  pl=mod.TspRoutePlanner();pl.dense=True
  t=time.monotonic();order,targets,legs=pl.plan(*start,items,12)
  print(run,mod.__name__,sum(legs),time.monotonic()-t,[round(math.dist(c['position'],z[0]),3) for c,z in zip(order,targets)])
  assert len(order)==10 and order[-1]['is_goal']
  for cp,target in zip(order,targets):
   assert new.inside(target[0]) and new.evaluate(*target,cp).level==3
import ast
ast.parse(Path('src/R5/krpc_strategy.py').read_bytes(),feature_version=(3,6))
pl=new.TspRoutePlanner()
pl.dense=True
cp=dict(items[0])
cp['score_bands']=[(.2,3),(.4,2),(.6,1)]
cp['roll_bands']=cp['centering_bands']=[(10,3),(20,2),(30,1)]
home=targets[-1]
assert pl.last_chance(start,home,cp,2) is None
assert pl.last_chance(start,home,order[-1],300) is None
opt=pl.last_chance(start,home,cp,300)
assert opt and new.evaluate(*opt,cp).level>=2
print('R5 syntax and last checkpoint checks passed')
