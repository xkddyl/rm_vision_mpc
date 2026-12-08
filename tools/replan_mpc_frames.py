#!/usr/bin/env python3
"""PC-only counterfactual: replan targets with captured sparse 5A observations."""
import argparse
import json
from pathlib import Path
from mpc_frame_analysis import FrameAnalyzer
from replay_mpc_frames import replay, clean_json


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    old=[json.loads(line) for line in args.input.read_text().splitlines() if line.strip()]
    new=replay(old,replan_feedback=True)
    assert len(old)==len(new)
    before,after=FrameAnalyzer(),FrameAnalyzer()
    rows=[]
    for source,result in zip(old,new):
        before.inspect(source)
        result['run_id']=source['run_id']+':feedback-replan'
        result['target']['id']=source['target']['id']
        rows.append(after.inspect(result))
    valid=sum(f['wire']['valid'] for f in new)
    summary=dict(frames=len(old),valid_frames=valid,invalid_frames=len(old)-valid,
                 before_yaw_jump_count=before.jump_count,before_max_yaw_step_deg=before.max_yaw_step_deg,
                 after_yaw_jump_count=after.jump_count,after_max_yaw_step_deg=after.max_yaw_step_deg,
                 after_speed_jump_count=sum(bool(row['speed_jump']) for row in rows),
                 observed_source='sparse captured 5A attitudes, not full 100Hz gyro telemetry',
                 hardware_verified=False,
                 anomalies=[r for r in rows if r['yaw_jump'] or r['speed_jump']])
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(clean_json(summary),indent=2,allow_nan=False)+'\n')
    args.output.with_suffix('.jsonl').write_text(''.join(json.dumps(f,allow_nan=False)+'\n' for f in new))
    print(json.dumps({k:v for k,v in summary.items() if k!='anomalies'}))
    return 1 if summary['anomalies'] else 0


if __name__=='__main__':
    raise SystemExit(main())
