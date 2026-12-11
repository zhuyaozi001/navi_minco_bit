#!/usr/bin/env python3
"""Offline first-seen ground hypothesis audit, no navigation changes or GT input."""
import json, math
from collections import Counter
from pathlib import Path
import numpy as np

ROOT=Path('/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main/navi_minco_bit/docs/ai_refactor_records/data')
SAMPLES=[('opening','motion_imu_nearest',(-2.25,-1.95,-.1,.4),0),('static_box','negative_box',(-1.85,-1.70,.05,.35),0),('dynamic_box','dynamic_box',(-2.175,-1.975,.05,.35),16.5)]

def idx(x,r):return int(np.floor(float(x)/r+1e-5))
def run(folder,roi,after):
 c=Counter(); examples=[]; files=sorted(folder.glob('frame_*.npz'))
 for f in files:
  with np.load(f) as d:
   t=float(d['stamp']); r=float(d['resolution']); ox,oy=d['origin']; h,w=d['shape']; grid=d['grid'].reshape(h,w); reason=d['reason'].reshape(h,w)
   if t<after or abs(float(d['skew_s']))>.05:continue
   occ={(idx(p['x'],r),idx(p['y'],r),idx(p['z'],r)) for p in d['occupied']}; unk={(idx(p['x'],r),idx(p['y'],r),idx(p['z'],r)) for p in d['unknown']}
   seeds={}; entries=[]
   for p in d['height']:
    x,y=float(p['x']),float(p['y']); ix=int(np.floor((x-ox)/r));iy=int(np.floor((y-oy)/r))
    if not (0<=ix<w and 0<=iy<h):continue
    key=(idx(x,r),idx(y,r)); state=int(grid[iy,ix]); why=int(reason[iy,ix]); ground=float(p['ground_z'])
    if state==66 and why in (2,4) and math.isfinite(ground):
     g=idx(ground,r);band=[(key[0],key[1],g+n) for n in (1,2)]
     if not any(q in occ or q in unk for q in band):seeds[key]=ground
    if roi[0]<=x<roi[1] and roi[2]<=y<roi[3] and state==100:entries.append((key,x,y,why))
   for (gx,gy),x,y,why in entries:
    c['occupied_column_frames']+=1
    nearby=[seeds[(gx+dx,gy+dy)] for dx in range(-6,7) for dy in range(-6,7) if 0<dx*dx+dy*dy<=36 and (gx+dx,gy+dy) in seeds]
    if len(nearby)<3:c['no_3_ground_neighbors']+=1;continue
    low=np.percentile(nearby,25); near=[v for v in nearby if abs(v-low)<=r+.0001]
    if len(near)<3:c['no_consistent_ground']+=1;continue
    ground=float(np.median(near)); z=idx(ground,r)
    if (z+1)*r < -.5 or (z+5)*r >= .5:
     c['outside_recorded_voxel_height']+=1;continue
    cells=[(gx,gy,z+n) for n in range(1,5)]; nocc=sum(q in occ for q in cells); nunknown=sum(q in unk for q in cells)
    c['neighbor_ground_found']+=1
    label='body_occupied' if nocc else ('body_unknown' if nunknown else 'body_all_observed_free')
    c[label]+=1
    if label == 'body_all_observed_free':
     fifth=(gx,gy,z+5)
     c['fifth_layer_occupied' if fifth in occ else ('fifth_layer_unknown' if fifth in unk else 'fifth_layer_free')] += 1
    if len(examples)<12:examples.append({'t':round(t,3),'xy':[round(x,3),round(y,3)],'reason':why,'ground':round(ground,3),'seed_count':len(near),'occupied_voxels':nocc,'unknown_voxels':nunknown,'skew_s':float(d['skew_s'])})
 return {'frames':len(files),'roi':roi,'after_s':after,'counts':dict(c),'examples':examples}
result={'method':'exploratory neighbor floor candidate from 3 local PASSABLE ground seeds with first two body voxels observed free; inspect four voxel centers above inferred ground (0.05–0.20 m); no changes to projection or navigation','limits':['only recorded bounding window','time skew <=50 ms','occupancy and unknown are bounded visual outputs; candidate is not a ground-truth label','unknown is not treated as free','ROI samples are not whole scene','four voxel-center sampling is not full robot collision envelope'], 'results':{n:run(ROOT/'20261208_ground_memory_benchmark'/folder,roi,t) for n,folder,roi,t in SAMPLES}}
out=ROOT/'20261209_first_seen'/'neighbor_ground_probe.json';out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v['counts'] for k,v in result['results'].items()},indent=2))
