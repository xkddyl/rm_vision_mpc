"""Pure, read-only diagnostics for an atomic /serial_driver/mpc_frame record."""
import math


def wrapped(value):
    return math.remainder(value, 2 * math.pi)


class FrameAnalyzer:
    def __init__(self):
        self.previous = None
        self.jump_count = 0
        self.max_yaw_step_deg = 0.0

    def inspect(self, frame):
        if frame.get('schema') not in (1, 2, 3):
            raise ValueError('unsupported MPC diagnostic schema')
        wire = frame['wire']
        refs = frame['reference']
        plan = frame['plan']
        cfg = frame['config']
        row = dict(frame_id=frame['frame_id'], sequence=wire['sequence'],
                   valid=float(wire['valid']), reference_switches=0,
                   yaw_step_deg=math.nan, yaw_step_bound_deg=math.nan,
                   yaw_speed_step=math.nan, yaw_speed_step_bound=math.nan,
                   yaw_jump=0., speed_jump=0., adjacent=0., acquisition=0.,
                   sequence_order_error=0., sequence_gap=0.,
                   yaw_mid_step_deg=math.nan, target_id_changed=0.,
                   initial_yaw_rate=math.nan, initial_yaw_rate_clipped=0.,
                   yaw_reference_rad=math.nan, yaw_plan_rad=math.nan,
                   yaw_command_rad=math.nan, yaw_feedback_rad=math.nan,
                   pitch_reference_rad=math.nan, pitch_plan_rad=math.nan,
                   pitch_command_rad=math.nan, pitch_feedback_rad=math.nan,
                   yaw_plan_minus_reference_deg=math.nan,
                   feedback_transport_age_ms=frame['feedback']['transport_age_ms'])
        ids = frame['armor_indices']
        row['reference_switches'] = sum(a != b for a, b in zip(ids, ids[1:]))
        if len(refs) >= 2 and all(v is not None for pair in refs[:2] for v in pair):
            row['initial_yaw_rate'] = wrapped(refs[1][0] - refs[0][0]) / cfg['dt']
            row['initial_yaw_rate_clipped'] = float(abs(row['initial_yaw_rate']) > cfg['limits'][0])
        if refs:
            point=0 if cfg.get('feedback_origin') else len(refs)//2
            row['yaw_reference_rad'], row['pitch_reference_rad'] = refs[point]
        if plan is not None:
            row['yaw_plan_rad'], row['pitch_plan_rad'] = plan[:2]
            if row['yaw_reference_rad'] is not None and plan[0] is not None:
                row['yaw_plan_minus_reference_deg'] = math.degrees(wrapped(plan[0] - row['yaw_reference_rad']))
        if wire['valid']:
            row['yaw_command_rad'], row['pitch_command_rad'] = wire['state'][:2]
        if frame['feedback']['available']:
            row['yaw_feedback_rad'] = frame['feedback']['rpy'][2]
            row['pitch_feedback_rad'] = frame['feedback']['rpy'][1]
        prev = self.previous
        same_run = prev is not None and frame['run_id'] == prev['run_id']
        if same_run and wire['valid']:
            dt = (frame['origin_steady_ns'] - prev['origin_steady_ns']) / 1e9
            delta_sequence = (wire['sequence'] - prev['wire']['sequence']) & 0xffff
            if delta_sequence == 0 or delta_sequence >= 0x8000:
                row['sequence_order_error'] = 1.
                row['yaw_jump_count'] = float(self.jump_count)
                row['max_yaw_step_deg'] = self.max_yaw_step_deg
                return row
            in_order = delta_sequence == 1 and frame['frame_id'] == prev['frame_id'] + 1
            row['sequence_gap'] = float(not in_order)
            # Gaps, invalid/revoked commands and a new process are labeled, not
            # silently treated as continuity passes. No control output is gated.
            if prev['wire']['valid'] and in_order and 0 < dt <= prev['wire']['ttl_ms']/1000:
                row['adjacent'] = 1.
                row['yaw_step_deg'] = math.degrees(wrapped(wire['state'][0] - prev['wire']['state'][0]))
                limit = min(cfg['limits'][0], prev['config']['limits'][0])
                row['yaw_step_bound_deg'] = math.degrees(limit * dt)
                row['yaw_speed_step'] = wire['state'][2] - prev['wire']['state'][2]
                row['yaw_speed_step_bound'] = min(cfg['limits'][2], prev['config']['limits'][2]) * dt
                row['yaw_jump'] = float(abs(row['yaw_step_deg']) > row['yaw_step_bound_deg'] + 1e-5)
                row['speed_jump'] = float(abs(row['yaw_speed_step']) > row['yaw_speed_step_bound'] + 1e-6)
                if refs and prev['reference']:
                    row['yaw_mid_step_deg'] = math.degrees(wrapped(
                        refs[0 if cfg.get('feedback_origin') else len(refs)//2][0] -
                        prev['reference'][0 if prev['config'].get('feedback_origin') else len(prev['reference'])//2][0]))
                row['target_id_changed'] = float(frame['target']['id'] != prev['target']['id'])
                self.jump_count += int(row['yaw_jump'])
                self.max_yaw_step_deg = max(self.max_yaw_step_deg, abs(row['yaw_step_deg']))
            else:
                row['acquisition'] = 1.
        elif wire['valid']:
            row['acquisition'] = 1.
        row['yaw_jump_count'] = float(self.jump_count)
        row['max_yaw_step_deg'] = self.max_yaw_step_deg
        self.previous = frame
        return row
