import re,json,itertools,sys,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from src.R4 import krpc_strategy as r4
s=(Path(__file__).resolve().parents[1]/'runs/r4-hard/user_program_output.log').read_text(encoding='utf8')
pts={int(k):(json.loads(p),json.loads(q)) for k,p,q in re.findall(r'R3 CP (\d+) center=(\[.*?\]) aim=(\[.*?\])',s)}
pts[0]=tuple(map(json.loads,re.search(r'start pose=(\[.*?\]) quat=(\[.*?\])',s).groups()))
pl=r4.TspRoutePlanner()
tour=(9,2,4,8,11,10,5,3,1)
for a,b,seq in [(1,1.04,tour),(.93,1.01,tour[-3:]),(.96,1.01,tour[-2:])]:
 pl.linear,pl.angular=a,b
 edges={(i,j):pl.cost(x,y) for i,x in pts.items() for j,y in pts.items()}
 def cost(o):
  route=(0,)+tour[:-len(seq)]+o+(12,)
  return sum(edges[i,j] for i,j in zip(route,route[1:]))
 print(a,cost(seq),sorted((cost(o),o) for o in itertools.permutations(seq))[:3])
print([(i,j,round(math.dist(pts[i][0],pts[j][0]),2),round(math.degrees(r4.M.quat_angle_rad(pts[i][1],pts[j][1])),2),round(edges[i,j],2)) for i,j in [(3,1),(1,12),(3,12)]])
