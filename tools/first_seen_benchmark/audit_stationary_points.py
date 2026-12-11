#!/usr/bin/env python3
"""Inspect same-column point heights for stationary R104 red cells; diagnostic only."""
import json,sqlite3,sys,math
from pathlib import Path
from collections import Counter
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
ROOT=Path('/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main/navi_minco_bit');sys.path.insert(0,str(ROOT/'tools/fireline_filter'));from replay_input import cloud_array
D=ROOT/'docs/ai_refactor_records/data/20261208_r104_stationary';db=sqlite3.connect(f'file:{D}/live.sqlite?mode=ro',uri=True)
counts=Counter(); samples=[]
for line in (D/'history.jsonl').open():
 f=json.loads(line)
 if f['type']!='projection':continue
 t=f['stamp'];cells=f['cells']; targets=[p for p in cells if p['grid']==100 and abs(p['x']+2.075)<.01 and -.54<p['y']<-.40]
 if not targets:continue
 row=db.execute("select stamp,data from messages where topic='registered' order by abs(stamp-?) limit 1",(t,)).fetchone()
 if not row or abs(row[0]-t)>.05:continue
 a=cloud_array(deserialize_message(row[1],PointCloud2));a=a[np.isfinite(a['x'])&np.isfinite(a['y'])&np.isfinite(a['z'])]
 for p in targets:
  x,y=p['x'],p['y'];n=[q['ground_z'] for q in cells if q['grid']==66 and q.get('reason') in (2,4) and q.get('ground_z') is not None and 0<(q['x']-x)**2+(q['y']-y)**2<=.3**2]
  counts['red_cell_frames']+=1
  if len(n)<3:counts['insufficient_neighbor_floors']+=1;continue
  ground=float(np.median(n)); pts=a[(a['x']>=x-.025)&(a['x']<x+.025)&(a['y']>=y-.025)&(a['y']<y+.025)]; z=pts['z'];z=z[z>ground+.02]
  if not len(z):counts['no_current_column_returns']+=1;continue
  clearance=float(np.min(z)-ground); key='return_below_024' if clearance<.24 else 'returns_at_or_above_024';counts[key]+=1
  if len(samples)<20:samples.append({'projection_time':t,'point_time':row[0],'xy':[x,y],'neighbor_ground_m':ground,'neighbor_count':len(n),'current_points':len(z),'nearest_point_height_above_ground_m':clearance})
result={'method':'three fixed red columns; nearest current registered cloud <= 50 ms, median of nearby PASSABLE ground estimates; examine lowest current point above that ground','counts':dict(counts),'samples':samples,'limits':['no point-to-voxel causal id','one current frame does not capture prior occupied evidence','ground estimates and sensor pose are uncertain','not a robot collision envelope or false-positive rate','this does not classify nearby actual obstacles']}
out=ROOT/'docs/ai_refactor_records/data/20261209_first_seen/stationary_raw_height.json';out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result['counts'],indent=2))
