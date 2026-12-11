import sqlite3, math,json
from pathlib import Path
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid
p=Path('/home/gwood/codex_artifacts/module_repair/random_route_candidates/runs/r104_no_continuity_120s_20261207/R104/bag/bag_0.db3')
c=sqlite3.connect(f'file:{p}?mode=ro',uri=True);ids=dict(c.execute('select name,id from topics'))
out=Path('docs/ai_refactor_records/data/20261208_opening_coverage');
for t in [25.,28.5,30.,31.5]:
 types=[]
 for topic in ['/rog_map/layer_type','/rog_map/layer_reason']:
  row=c.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by abs(timestamp-?) limit 1',(ids[topic],int((t-.13)*1e9),int((t+.13)*1e9),int(t*1e9))).fetchone()
  if not row: break
  types.append((row[0]/1e9,deserialize_message(row[1],OccupancyGrid)))
 if len(types)!=2 or abs(types[0][0]-types[1][0])>.02:continue
 g=types[0][1];r=types[1][1];res=g.info.resolution;ox=g.info.origin.position.x;oy=g.info.origin.position.y;cells=[]
 for iy in range(max(0,math.ceil((1.7-oy)/res-.5)),min(g.info.height,math.ceil((2.4-oy)/res-.5))):
  for ix in range(max(0,math.ceil((14.7-ox)/res-.5)),min(g.info.width,math.ceil((15.4-ox)/res-.5))):
   k=iy*g.info.width+ix;cells.append({'x':ox+(ix+.5)*res,'y':oy+(iy+.5)*res,'type':int(g.data[k]),'reason':int(r.data[k])})
 (out/f'snapshot_{t:.1f}.json').write_text(json.dumps({'time':t,'map_time':types[0][0],'reason_time':types[1][0],'frame':g.header.frame_id,'res':res,'cells':cells},indent=2)+'\n')
