#!/usr/bin/env python3
"""Summarize instrumented Gazebo contact messages; absent topics are never a clean result."""
import argparse
import json
import sqlite3
from collections import Counter
from pathlib import Path
from rclpy.serialization import deserialize_message
from ros_gz_interfaces.msg import Contacts

LINKS=('front_left_wheel','front_right_wheel','rear_left_wheel','rear_right_wheel','sim_lidar_left','sim_lidar_right')

def summarize(bag):
    dbfiles=list(Path(bag).glob('*.db3'))
    if len(dbfiles)!=1: raise ValueError('expected one sqlite bag')
    db=sqlite3.connect('file:'+str(dbfiles[0])+'?mode=ro',uri=True)
    topics=dict(db.execute('select name,id from topics')); per={}; events=[]; classes=Counter(); samples=Counter()
    for link in LINKS:
        topic='/benchmark/contact/'+link
        if topic not in topics:
            per[link]={'messages':0,'contacts':0,'status':'unobserved'};continue
        messages=contacts=0
        for timestamp,data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(topics[topic],)):
            messages+=1; msg=deserialize_message(data,Contacts)
            for c in msg.contacts:
                contacts+=1
                normals=[[n.x,n.y,n.z] for n in c.normals]
                if not link.endswith('wheel'):
                    kind='lidar_contact'
                elif not normals:
                    kind='wheel_contact_unclassified'
                elif all(abs(n[2])>=0.7 for n in normals):
                    kind='wheel_support_candidate'
                else:
                    kind='wheel_non_support_candidate'
                classes[kind]+=1
                if samples[link]<10:
                    events.append({'timestamp_ns':timestamp,'link':link,'collision1':c.collision1.name,
                                   'collision2':c.collision2.name,'depths_m':list(c.depths),
                                   'normals':normals,'classification':kind})
                    samples[link]+=1
        per[link]={'messages':messages,'contacts':contacts,'status':'observed' if messages else 'unobserved'}
    return {'sensor_coverage':per,'events':events,'events_truncated':sum(classes.values())>len(events),
       'contact_counts':dict(classes),
       'coverage_complete':all(x['messages']>0 for x in per.values()),
       'limitations':['An absent or silent contact topic does not establish absence of collision.',
       'Wheel contacts without normals are unclassified; support classification with normals is a heuristic.',
       'Only SDF collision bodies are instrumented; no vehicle chassis body collision exists in this model.']}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--output',required=True);a=p.parse_args()
    result=summarize(a.bag);Path(a.output).write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('events','limitations')},ensure_ascii=False))
if __name__=='__main__': main()
