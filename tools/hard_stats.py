import json,math,csv
from pathlib import Path
p=Path(__import__('sys').argv[1])
r,n,g,e,c=json.loads((p/'motion.json').read_text())
def at(rows,t):return min(rows,key=lambda x:abs(x[0]-t))
with (p/'flight.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow('CP move_s accel_s cruise_s decel_s rotation_only_s overlap_s low_both_s wait_s err_end_cm err_check_cm err_after1s_cm nav_vs_true_cm'.split())
 for (a,q),(b,),(t,k) in zip(g[-9:],e[-9:],c):
  d=[0]*6
  for i,(s,x,v,o) in enumerate(r):
   if a<=s<b:
    h=r[i+1][0]-s
    if v>.02:
     dv=(r[i+6][2]-r[i-6][2])/(r[i+6][0]-r[i-6][0])
     j=0 if dv>.005 else 2 if dv<-.005 else 1
     if o>.05:d[4]+=h
    else:j=3 if o>.05 else 5
    d[j]+=h
  z=[k]+[round(x,2) for x in [b-a,*d,t-b,*[100*math.dist(at(r,u)[1],q) for u in (b,t,t+1)],100*math.dist(at(r,t)[1],at(n,t)[1])]]
  w.writerow(z);print(z)
  if k in [10,11]:
   print('min',min((round(100*math.dist(x,q),2),round(s-b,2)) for s,x,v,o in r if a<s<t),at(r,t)[2:])
