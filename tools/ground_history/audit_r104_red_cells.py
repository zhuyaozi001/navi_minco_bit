import sqlite3,json,sys,math
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
sys.path.insert(0,'tools/fireline_filter');from replay_input import cloud_array
src='/home/gwood/codex_artifacts/module_repair/random_route_candidates/runs/r104_no_continuity_120s_20261207/R104/bag/bag_0.db3';db=sqlite3.connect('file:'+src+'?mode=ro',uri=True);ids=dict(db.execute('select name,id from topics'));out=Path('docs/ai_refactor_records/data/20261208_opening_coverage')
def nearest(name,typ,t,dt):
 if name not in ids:return None,None
 r=db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by abs(timestamp-?) limit 1',(ids[name],int((t-dt)*1e9),int((t+dt)*1e9),int(t*1e9))).fetchone()
 return (r[0]/1e9,deserialize_message(r[1],typ)) if r else (None,None)
def coord(p):return [p.x,p.y,p.z]
for n in (25.,28.5,30.):
 s=json.loads((out/f'snapshot_{n:.1f}.json').read_text());t=s['map_time'];ht,h=nearest('/rog_map/layer_height_delta',PointCloud2,t,.02);gt,g=nearest('/sim/ground_truth/odom',Odometry,t,.1);ot,o=nearest('/aft_mapped_to_init',Odometry,t,.1);ft,f=nearest('/rog_map/field',PointCloud2,t,.1)
 data={'time':t,'height_time':ht,'gt_time':gt,'odom_time':ot,'field_time':ft,'height_frame':h.header.frame_id if h else None,'field_frame':f.header.frame_id if f else None,'gt':coord(g.pose.pose.position) if g else None,'odom':coord(o.pose.pose.position) if o else None,'red_cells':[]}
 if not h:print('missing height',n);continue
 a=cloud_array(h);print('time',n,'height dt',ht-t,'fields',a.dtype.names,'heightframe',h.header.frame_id,'GT',data['gt'],'odom',data['odom'])
 if f:print('field fields',cloud_array(f).dtype.names)
 # points may be expressed in map or camera frame; do not assume until frame is checked
 for cell in s['cells']:
  if cell['type']!=100:continue
  sel=a[(np.abs(a['x']-cell['x'])<.025)&(np.abs(a['y']-cell['y'])<.025)]
  entry={**cell,'height':[]}
  for p in sel:
   entry['height'].append({k:float(p[k]) if np.isfinite(p[k]) else None for k in a.dtype.names})
  data['red_cells'].append(entry)
 (out/f'red_details_{n:.1f}.json').write_text(json.dumps(data,indent=2)+'\n')
 print('red',len(data['red_cells']),'with height',sum(bool(x['height']) for x in data['red_cells']))
