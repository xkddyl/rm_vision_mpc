#!/usr/bin/env python3
"""Counterfactual reference progression on saved observations. No device/ROS access."""
import argparse
import json
import math
from pathlib import Path
from replay_mpc_frames import replay
from check_feedback_output import inspect

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--start-s',type=float,default=-math.inf)
    p.add_argument('--end-s',type=float,default=math.inf)
    a=p.parse_args()
    frames=[]
    with a.input.open() as stream:
        for line in stream:
            if not line.strip():continue
            f=json.loads(line);t=f['target_stamp_ns']/1e9+f['message_age_s']
            if a.start_s<=t<=a.end_s:frames.append(f)
    result=replay(frames,replan_reference=True) if frames else []
    for old,new in zip(frames,result):
        for key in ['run_id','frame_id','target_stamp_ns','feedback','raw_initial_velocity','initial_model_limited']:
            new[key]=old[key]
        new['counterfactual']=True
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(''.join(json.dumps(x,allow_nan=False)+'\n' for x in result))
    report=inspect(result)
    report.update(counterfactual=True,requires_matching_MCU_governor=True,
                  hardware_motion_verified=False)
    valid=[f for f in result if f['wire']['valid']]
    if valid:
        q=[f['plan'][0] for f in valid];old=[f['plan'][0] for f in frames if f['plan']]
        report['old_yaw_span_deg']=math.degrees(max(old)-min(old))
        report['new_yaw_span_deg']=math.degrees(max(q)-min(q))
    a.output.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report))
    return 1 if report['errors'] else 0 if valid else 2
if __name__=='__main__':raise SystemExit(main())
