import sqlite3,json,csv,math
from pathlib import Path
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid
p='/home/gwood/codex_artifacts/module_repair/random_route_candidates/runs/r104_no_continuity_120s_20261207/R104/bag/bag_0.db3';db=sqlite3.connect('file:'+p+'?mode=ro',uri=True);ids=dict(db.execute('select name,id from topics'));out=Path('docs/ai_refactor_records/data/20261208_opening_coverage');rows=[]
for tick in range(20,94):
 t=tick/2;r=db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by abs(timestamp-?) limit 1',(ids['/rog_map/layer_type'],int((t-.13)*1e9),int((t+.13)*1e9),int(t*1e9))).fetchone()
 if not r:continue
 g=deserialize_message(r[1],OccupancyGrid);res=g.info.resolution;ox=g.info.origin.position.x;oy=g.info.origin.position.y;ix=math.floor((15.075-ox)/res);values=[]
 for k in range(14):
  y=1.725+.05*k;iy=math.floor((y-oy)/res)
  if 0<=ix<g.info.width and 0<=iy<g.info.height:values.append(int(g.data[iy*g.info.width+ix]))
  else:values.append(None)
 def longest(allowed):
  best=cur=0
  for v in values:
   cur=cur+1 if v in allowed else 0;best=max(best,cur)
  return best
 rows.append({'t':t,'map_t':r[0]/1e9,'visible':sum(v is not None for v in values),'occupied':values.count(100),'longest_known_free_m':round(.05*longest({33,66}),3),'longest_nonoccupied_m':round(.05*longest({0,33,66}),3),'types':values})
(out/'strip_timeline.json').write_text(json.dumps(rows,indent=2)+'\n');valid=[r for r in rows if r['visible']==14];print('complete frames',len(valid),'interval',valid[0]['t'],valid[-1]['t']);print('nonoccupied width < 0.358',sum(r['longest_nonoccupied_m']<.358 for r in valid),'knownfree < 0.358',sum(r['longest_known_free_m']<.358 for r in valid));print('red>=5',sum(r['occupied']>=5 for r in valid))
