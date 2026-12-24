#!/usr/bin/env python3
"""Stage 7A postprocessor. Computes invalid-polygon windows from measured CSV.
Uses standard Python; no ROS/MuJoCo needed. No invented success metrics.
"""
import csv
import json
import math
from pathlib import Path
import sys


def analyze(out):
    path=out/'stage7_timeseries.csv'
    if not path.is_file():
        raise FileNotFoundError(f'No stage7_timeseries.csv in {out}')
    with path.open(newline='',encoding='utf-8') as f:rows=list(csv.DictReader(f))
    post=[r for r in rows if r['phase']=='7A_RECOVERY']
    windows=[];active=[]
    for r in post:
        if r['support_valid']=='0':
            active.append(r)
        elif active:
            windows.append(active);active=[]
    if active:windows.append(active)

    def summarize_segment(segment):
        vals=lambda key:[float(r[key]) for r in segment if r.get(key) not in (None,'','nan') and math.isfinite(float(r[key]))]
        out={'start_time_s':float(segment[0]['time_s']),
             'end_time_s':float(segment[-1]['time_s']),
             'sample_count':len(segment),
             'sampled_duration_estimate_s':round(len(segment)*.01,4)}
        for key in ('support_area_m2','left_force_n','right_force_n',
                    'right_foot_pitch_deg','left_foot_pitch_deg','cop_x_m','cop_y_m'):
            v=vals(key)
            out[key+'_range']=[min(v),max(v)] if v else None
        return out

    segments=[summarize_segment(x) for x in windows]
    result={
        'scope':'7A separate backward push probe; NOT the historic 6L run',
        'push_force_n':-40.0,'push_duration_s':.1,
        'postpush_samples':len(post),
        'invalid_polygon_samples':sum(len(w) for w in windows),
        'invalid_windows':segments,
        'caveats':['Contact hull is a quasi-static diagnostic, not dynamic stability proof',
                   'Contact geometry failure may arise from foot edge rocking or solver point reduction; inspect raw samples',
                   'Timing depends on sample rate; measured 7A is a separate new trial'],
        'raw_contacts_file':'stage7_contacts.jsonl',
    }
    with (out/'stage7_contact_diagnosis.json').open('w',encoding='utf-8') as f:
        json.dump(result,f,indent=2)
    print('7A contact postprocessor:')
    print(' postpush samples:',len(post),' invalid:',result['invalid_polygon_samples'])
    for w in segments:
        print(f' invalid window {w["start_time_s"]:.2f}–{w["end_time_s"]:.2f} s, {w["sample_count"]} samples; loads and pitch in JSON')
    print(' wrote:',out/'stage7_contact_diagnosis.json')
    return result


if __name__=='__main__':
    if len(sys.argv)!=2:
        print('Usage: python3 scripts/stage7/stage7_analyze.py results/local/stage7_<timestamp>',file=sys.stderr)
        sys.exit(2)
    analyze(Path(sys.argv[1]))
