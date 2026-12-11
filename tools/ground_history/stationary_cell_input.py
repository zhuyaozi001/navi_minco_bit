import sqlite3,json,sys
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
sys.path.insert(0,'tools/fireline_filter');from replay_input import cloud_array
out=Path('docs/ai_refactor_records/data/20261208_stationary_gate');db=sqlite3.connect(out/'live.sqlite');rows=[]
for t,b in db.execute("select stamp,data from messages where topic='registered' order by stamp"):
 a=cloud_array(deserialize_message(b,PointCloud2));s=a[(a['x']>=1.90)&(a['x']<1.95)&(a['y']>=.5)&(a['y']<.55)&np.isfinite(a['z'])]
 z=np.round(s['z'].astype(float),4).tolist();rows.append({'t':t,'points':len(z),'z':sorted(z)})
(out/'input_cell_timeline.json').write_text(json.dumps(rows,indent=2)+'\n')
for r in rows:
 if 3.7<=r['t']<=6.5:print(r)
