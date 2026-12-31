import sys,math,json
from pathlib import Path

from rosbags.highlevel import AnyReader
p=Path(sys.argv[1])
def v(x):return [x.x,x.y,x.z]
data=[[],[],[],[],[]]
topics=['/nav/true/navigation','/sensor_fusion/navigation','/ctl/command/goal','/ctl/command/result','/event/checkpoint_passed/goal']
with AnyReader([p/'simulation.bag']) as r:
 for c,t,b in r.messages(connections=[x for x in r.connections if x.topic in topics]):
  i=topics.index(c.topic);t/=1e9
  if i<2 and data[i] and t-data[i][-1][0]<.025:continue
  m=r.deserialize(b,c.msgtype)
  if i<2:a=[v(m.pose.pose.position),math.hypot(*v(m.twist.linear)),math.hypot(*v(m.twist.angular))]
  elif i==2:a=[v(m.goal.target.pose.position)]
  elif i==3:a=[]
  else:a=[m.goal.checkpoint_id]
  data[i].append([t,*a])
(p/'motion.json').write_text(json.dumps(data))
print([len(x) for x in data],data[3:])
