#!/usr/bin/env python3
"""Independent bounds check of recorded feedback-origin trajectories. No device access."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def inspect(frames):
    errors=[]
    previous=None
    gaps=0
    for f in frames:
        key=dict(frame_id=f['frame_id'])
        state=f.get('initial_state')
        plan=f['plan']
        limits=f['config']['limits']
        if f.get('schema') not in (2,3) or not f['config'].get('feedback_origin'):
            errors.append(dict(key,reason='not_feedback_origin'));continue
        if state is None:
            if f['wire']['valid']:errors.append(dict(key,reason='valid_without_observed_state'))
            previous=None;continue
        if not all(math.isfinite(x) for x in state):
            errors.append(dict(key,reason='nonfinite_state'));continue
        if plan is not None:
            seed=f.get('reference_initial') if f['config'].get('reference_progression') else state
            if seed is None or any(abs(a-b)>1e-10 for a,b in zip(plan[:4],seed)):
                errors.append(dict(key,reason='plan_does_not_start_at_observed_state'))
            for axis in [0,1]:
                speed,acc=plan[2+axis],plan[4+axis]
                hold=f['config']['ttl_ms']/1000
                if abs(speed)>limits[axis]+1e-6 or abs(acc)>limits[2+axis]+1e-6 or abs(speed+hold*acc)>limits[axis]+1e-6:
                    errors.append(dict(key,axis=axis,reason='packet_hold_bounds'))
        if plan is not None and f['config'].get('reference_progression'):
            seed=f.get('reference_initial')
            if f.get('reference_carried'):
                if previous is None or not previous['wire']['valid']:
                    errors.append(dict(key,reason='reference_carried_without_valid_history'))
                else:
                    dt=(f['origin_steady_ns']-previous['origin_steady_ns'])/1e9
                    if not 0<dt<=f['config']['ttl_ms']/1000:
                        errors.append(dict(key,reason='reference_carried_across_deadline'))
                    else:
                        p=previous['wire']['state']
                        expected=[math.remainder(p[0]+p[2]*dt+.5*p[4]*dt*dt,2*math.pi),
                                  p[1]+p[3]*dt+.5*p[5]*dt*dt,
                                  max(-limits[0],min(limits[0],p[2]+p[4]*dt)),
                                  max(-limits[1],min(limits[1],p[3]+p[5]*dt))]
                        if seed is None or any(abs(a-b)>1e-9 for a,b in zip(seed,expected)):
                            errors.append(dict(key,reason='reference_seed_history_mismatch'))
            elif seed is None or any(abs(a-b)>1e-10 for a,b in zip(seed,state)):
                errors.append(dict(key,reason='reference_acquisition_not_measured'))
        if previous is not None:
            dt=(f['origin_steady_ns']-previous['origin_steady_ns'])/1e9
            adjacent=(f['run_id']==previous['run_id'] and f['frame_id']==previous['frame_id']+1 and 0<dt<=.04)
            if adjacent:
                for axis in [0,1]:
                    delta=state[axis]-previous['initial_state'][axis]
                    if axis==0:delta=math.remainder(delta,2*math.pi)
                    if abs(delta)>limits[axis]*dt+1e-8:
                        errors.append(dict(key,axis=axis,reason='state_angle_step'))
                    if abs(state[axis+2]-previous['initial_state'][axis+2])>limits[axis+2]*dt+1e-8:
                        errors.append(dict(key,axis=axis,reason='state_speed_step'))
            else:gaps+=1
        previous=f
    return dict(frames=len(frames),valid_frames=sum(f['wire']['valid'] for f in frames),
                observed_state_frames=sum(f.get('initial_state') is not None for f in frames),
                model_limited_frames=sum(f.get('initial_model_limited',False) for f in frames),
                invalid_reasons=dict(Counter(f['reason'] for f in frames if not f['wire']['valid'])),
                observed_gaps=gaps,errors=errors,hardware_motion_verified=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    result=inspect([json.loads(line) for line in args.input.read_text().splitlines() if line.strip()])
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    return 1 if result['errors'] else 0 if result['valid_frames'] else 2


if __name__=='__main__':
    raise SystemExit(main())
