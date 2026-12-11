#!/usr/bin/env python3
"""Summarize ten existing R104 recordings without rerunning simulation."""
import csv,json,re,sqlite3
from collections import Counter
from pathlib import Path
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
base=Path('/home/gwood/codex_artifacts/module_repair/random_route_candidates'); batch=base/'batches/r104_trace10_20261207'; prior=json.loads((batch/'deep_analysis.json').read_text()); rows=[]
for item in prior:
 d=base/'runs'/('r104_trace10_20261207_'+item['id'])/'R104'; db=sqlite3.connect(f'file:{d}/bag/bag_0.db3?mode=ro',uri=True); tid=db.execute("select id from topics where name='/backend_node/localization_state'").fetchone()[0];prev=None; transitions=[]
 for ts,blob in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tid,)):
  msg=deserialize_message(blob,String); v=dict(p.split('=',1) for p in msg.data.split(';') if '=' in p); key=(v.get('status'),v.get('pose_trusted'))
  if key!=prev:transitions.append({'t':round(ts/1e9,3),'status':key[0],'trusted':key[1],'reason':v.get('reason')});prev=key
 db.close()
 planner=list(csv.DictReader((d/'planner.csv').open())); counts=Counter(x['failure_reason'] for x in planner)
 sim=(d/'simulation.log').read_text(errors='replace'); ack=len(re.findall(r'Timed out while waiting for action server to acknowledge goal request for compute_path_to_pose',sim,re.I));backup=len(re.findall(r'backup failed',sim,re.I))
 first_recovery=item['recoveries'][0]['start'] if item['recoveries'] else None
 first_normal=next((x['t'] for x in transitions if x['trusted']=='true'),None)
 losses=[x for x in transitions if x['trusted']=='false' and first_normal is not None and x['t']>first_normal and x['status'] in ('SUSPECT','LOST')]
 rows.append({'id':item['id'],'goal_result':item['goal_result'],'final_goal_m':item['final_goal_m'],'recovery_times_s':[x['start'] for x in item['recoveries']],'first_flip_45_s':item['first_flip_t'],'planner_counts':dict(counts),'dynamic_footprint_trace_count':item.get('trace_reasons',{}).get('dynamic_footprint',0),'navigation_goal_ack_timeouts':ack,'backup_failures':backup,'losses':losses,'first_loss_precedes_first_recorded_recovery':bool(losses and (first_recovery is None or losses[0]['t']<first_recovery)),'recording_dir':str(d)})
out=Path('/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main/navi_minco_bit/docs/ai_refactor_records/data/20261209_first_seen/ten_run_audit.json');out.write_text(json.dumps({'dataset':'R104 diagnostic 10 sequential runs, 2026-12-07, earlier config','notes':['planner calls are not independent runs','recover_path absence does not exclude other recovery behavior','localization-state transitions do not prove causal link'], 'runs':rows},ensure_ascii=False,indent=2)+'\n')
for x in rows:
 print(x['id'], 'status',x['goal_result'],'dist',round(x['final_goal_m'],3),'first_recovery',x['recovery_times_s'][:1],'first_false',[(z['t'],z['status'],(z['reason'] or '')[:65]) for z in x['losses'][:1]],'flip',x['first_flip_45_s'],'ack',x['navigation_goal_ack_timeouts'])
