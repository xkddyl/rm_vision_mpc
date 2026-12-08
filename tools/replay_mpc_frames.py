#!/usr/bin/env python3
"""Replay captured atomic frames through the actual C++ builder/solver/A6 packer."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile
from mpc_frame_analysis import FrameAnalyzer, wrapped

ROOT = Path(__file__).resolve().parents[1]


def request(f):
    c, t, w = f['config'], f['target'], f['wire']
    values = [f['frame_id'], c['horizon'], c['dt'], c['delay'], c['bullet_speed'], c['gravity'],
              int(c['mode'] == 'line_of_sight'), f['message_age_s'], int(t['tracking']), t['armors_num']]
    values += [t[n] for n in ['x', 'y', 'z', 'vx', 'vy', 'vz', 'yaw', 'v_yaw', 'radius_1', 'radius_2', 'dz']]
    values += c['limits'] + c['weights']
    values += [c['ttl_ms'], c['transport_age_ms'], c['pitch_min'], c['pitch_max'],
               c['target_timeout_ms'], f['elapsed_ms'], w['sequence'], w['host_ms']]
    initial = f.get('initial_state')
    values += [int(c.get('feedback_origin', False)), int(initial is not None)]
    values += initial if initial is not None else [0., 0., 0., 0.]
    values += f.get('previous_control', [0, 0., 0.])
    values += [f.get('initial_error') or '-']
    feedback=f['feedback']
    values += [f['origin_steady_ns'],int(feedback['available']),feedback.get('counter',0),
               feedback.get('received_steady_ns',0),feedback['rpy'][2],feedback['rpy'][1]]
    seed=f.get('reference_initial')
    values += [int(c.get('reference_progression', False)), int(seed is not None)]
    values += seed if seed is not None else [0.,0.,0.,0.]
    values += [int(f.get('reference_carried',False)), int(c.get('los_hold_tracked_armor',False))]
    return ' '.join('nan' if v is None else str(v) for v in values)


def equivalent(a, b, angle=False):
    if a is None or b is None:
        return a is None and b is None
    difference = wrapped(a-b) if angle else a-b
    return abs(difference) <= 1e-9 * max(1., abs(a), abs(b))


def compare_frames(frames, results):
    mismatches = []
    for expected, actual in zip(frames, results):
        why = []
        if len(expected['reference']) != len(actual['reference']) or any(
                not equivalent(a, b, index == 0)
                for old, new in zip(expected['reference'], actual['reference'])
                for index, (a, b) in enumerate(zip(old, new))):
            why.append('reference')
        if expected['armor_indices'] != actual['armor_indices']:
            why.append('candidate_selection')
        if ((expected['plan'] is None) != (actual['plan'] is None) or
                (expected['plan'] is not None and any(not equivalent(a, b) for a, b in
                                                     zip(expected['plan'], actual['plan'])))):
            why.append('solver')
        if expected['wire']['hex'] != actual['wire']['hex']:
            why.append('wire_bytes')
        if expected['reason'] != actual['reason']:
            why.append('reason')
        if why:
            mismatches.append(dict(run_id=expected['run_id'], frame_id=expected['frame_id'], fields=why))
    if len(frames) != len(results):
        mismatches.append({'fields': ['frame_count']})
    return mismatches


def clean_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: clean_json(v) for k, v in value.items()}
    if isinstance(value, list):
        return [clean_json(v) for v in value]
    return value


def replay(frames, replan_feedback=False, replan_reference=False):
    package = ROOT / 'src/rm_serial_driver'
    with tempfile.TemporaryDirectory(prefix='mpc-frame-replay-') as folder:
        exe = Path(folder) / 'replay'
        subprocess.run(['g++', '-std=c++14', '-O2', '-Wall', '-Wextra', '-Werror',
                        '-I'+str(package/'include'), str(ROOT/'tools/mpc_replay.cpp'),
                        str(package/'src/mpc_planner.cpp'), str(package/'src/crc.cpp'),
                        '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)]+(['--replan-reference'] if replan_reference else ['--replan-feedback'] if replan_feedback else []), input='\n'.join(request(f) for f in frames)+'\n',
                                capture_output=True, text=True, timeout=180)
        if result.returncode:
            raise RuntimeError(result.stderr)
        return [json.loads(line) for line in result.stdout.splitlines()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--max-frames', type=int, default=0)
    args = parser.parse_args()
    frames = [json.loads(line) for line in args.input.read_text().splitlines() if line.strip()]
    if args.max_frames > 0:
        frames = frames[:args.max_frames]
    results = replay(frames) if frames else []
    mismatches, analyses = compare_frames(frames, results), []
    analyzer = FrameAnalyzer()
    for expected in frames:
        analyses.append(analyzer.inspect(expected))
    valid = sum(bool(f['wire']['valid']) for f in frames)
    summary = dict(frames=len(frames), valid_frames=valid, invalid_frames=len(frames)-valid,
                   replay_mismatches=mismatches, yaw_jump_count=analyzer.jump_count,
                   max_yaw_step_deg=analyzer.max_yaw_step_deg,
                   candidate_switch_frames=sum(r['reference_switches'] > 0 for r in analyses),
                   initial_rate_clipped_frames=sum(bool(r['initial_yaw_rate_clipped']) for r in analyses),
                   acquisition_frames=sum(bool(r['acquisition']) for r in analyses),
                   observational_only=True, hardware_verified=False)
    summary['anomalies'] = [dict(run_id=f['run_id'], **a) for f, a in zip(frames, analyses)
                            if a['yaw_jump'] or a['speed_jump']]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(clean_json(summary), indent=2, allow_nan=False)+'\n')
    if analyses:
        with args.output.with_suffix('.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(analyses[0]))
            writer.writeheader()
            writer.writerows(analyses)
    print(json.dumps({k: v for k, v in summary.items() if k != 'anomalies'}))
    return 1 if mismatches else 0


if __name__ == '__main__':
    raise SystemExit(main())
