#!/usr/bin/env python3
"""Summarize completed waypoint runs without treating unattempted stages as failures."""
import argparse
import json
from collections import Counter
from pathlib import Path


def summarize(path):
    batch=json.loads(Path(path).read_text())
    routes=[]
    for route, item in batch['results'].items():
        if not item.get('result'):
            routes.append({'route':route,'status':'invalid','reason':'missing_result'})
            continue
        result=json.loads(Path(item['result']).read_text())
        stages=result.get('stages',[])
        routes.append({'route':route,'status':item['status'],
                       'attempted':len(stages),'passed_stages':sum(s['status']=='passed' for s in stages),
                       'failure_reason': next((s.get('reason') for s in stages if s['status'] in ('failed','invalid')),None),
                       'errors_m':[s['actual_distance_m'] for s in stages if 'actual_distance_m' in s],
                       'contact_screen':(item.get('static_contact_audit') or {}).get('status','not_evaluated')})
    valid=[r for r in routes if r['status'] in ('passed','failed')]
    attempted=sum(r.get('attempted',0) for r in valid); passed=sum(r.get('passed_stages',0) for r in valid)
    return {'planned':batch['summary']['planned'], 'completed':len(routes),
            'valid_routes':len(valid), 'routes_passed':sum(r['status']=='passed' for r in valid),
            'attempted_stages':attempted, 'passed_stages':passed,
            'failure_reasons':dict(Counter(r['failure_reason'] for r in valid if r.get('failure_reason'))),
            'contact_screens':dict(Counter(r.get('contact_screen','not_evaluated') for r in routes)),
            'limitations':['Unattempted stages are not failures.', 'Contact screening is sampled static geometry, not full-body or continuous collision detection.'],
            'routes':routes}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('batch');p.add_argument('--output')
    args=p.parse_args(); text=json.dumps(summarize(args.batch),ensure_ascii=False,indent=2)+'\n'
    if args.output: Path(args.output).write_text(text)
    else: print(text,end='')

if __name__=='__main__': main()
