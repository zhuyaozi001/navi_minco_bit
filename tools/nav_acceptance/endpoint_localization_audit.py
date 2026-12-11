#!/usr/bin/env python3
"""Compare last recorded localization and simulated odometry samples for diagnosis."""
import argparse
import json
import sqlite3
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry


def audit(run):
    run=Path(run); result=json.loads((run/'waypoints/result.json').read_text()); stage=result['stages'][-1]
    db=sqlite3.connect(str(next((run/'bag').glob('*.db3'))));ids=dict(db.execute('select name,id from topics'))
    def read(topic):
        return [(t,deserialize_message(data,Odometry)) for t,data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp desc limit 100',(ids[topic],))]
    truth, localization=read('/sim/ground_truth/odom'), read('/localization/odometry')
    t,gm=truth[0]; lt,lm=min(localization,key=lambda pair:abs(pair[0]-t))
    if abs(t-lt)>100_000_000: raise ValueError('samples more than 100 ms apart')
    p=lm.pose.pose.position;q=lm.pose.pose.orientation
    estimate=np.array([p.x,p.y,p.z])-Rotation.from_quat([q.x,q.y,q.z,q.w]).apply([0.,-.2,.17])
    g=gm.pose.pose.position;true=np.array([g.x,g.y,g.z]);target=stage['target']
    return {'run':str(run),'stage_index':stage['index'],'stage_status':stage['status'],
      'stage_recorded_truth_goal_m':stage.get('actual_distance_m'),
      'last_bag_estimate_truth_xy_m':float(np.linalg.norm(estimate[:2]-true[:2])),
      'last_bag_estimate_goal_xy_m':float(np.linalg.norm(estimate[:2]-[target['x'],target['y']])),
      'last_bag_truth_goal_xy_m':float(np.linalg.norm(true[:2]-[target['x'],target['y']])),
      'message_time_delta_ms':abs(t-lt)/1e6,'estimated_frame':lm.header.frame_id,
      'truth_frame':gm.header.frame_id,'lever_arm_m':[0.,-.2,.17],
      'limitations':['Uses last recorded bag messages, not exactly the benchmark settle sample.',
        'Transform assumes relay sensor-to-base lever arm and that map and simulated world XY align; validate before causal attribution.',
        'Estimation difference and endpoint distance do not by themselves establish causality.']}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run');p.add_argument('--output');args=p.parse_args()
    out=json.dumps(audit(args.run),ensure_ascii=False,indent=2)+'\n'
    if args.output:Path(args.output).write_text(out)
    else:print(out,end='')
if __name__=='__main__':main()
