#!/usr/bin/env python3
"""PC-only tests; no ROS import, USB access, node launch or motor control."""
import copy
import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest
from mpc_frame_analysis import FrameAnalyzer
from replay_mpc_frames import ROOT, clean_json, compare_frames, replay


def frame(seq=1, frame_id=1, yaw=0., speed=0., stamp=1_000_000_000, valid=True, run='a'):
    return dict(schema=1, run_id=run, frame_id=frame_id, origin_steady_ns=stamp,
                wire=dict(sequence=seq, valid=valid, ttl_ms=40, state=[yaw,0.,speed,0.,0.,0.]),
                reference=[[yaw,0.],[yaw,0.]], plan=[yaw,0.,speed,0.,0.,0.], armor_indices=[0,0],
                config=dict(dt=.01, limits=[5.,.6,20.,8.]), target=dict(id='plate'),
                feedback=dict(available=False, rpy=[0.,0.,0.], transport_age_ms=None))


class AnalyzerTests(unittest.TestCase):
    def test_schema2_schema3_preserve_scalar_and_continuity_fields(self):
        legacy=frame();legacy['schema']=2
        legacy['config']['feedback_origin']=True
        legacy['reference']=[[.2,.03],[.25,.04]]
        candidate=copy.deepcopy(legacy);candidate['schema']=3
        candidate['reference_initial']=[.1,.01,0.,0.]
        candidate['reference_carried']=True
        first=FrameAnalyzer().inspect(legacy);second=FrameAnalyzer().inspect(candidate)
        self.assertEqual(set(first),set(second))
        for key,value in first.items():
            if isinstance(value,float) and math.isnan(value):self.assertTrue(math.isnan(second[key]),key)
            else:self.assertEqual(value,second[key],key)
        self.assertEqual(second['yaw_reference_rad'],.2)
        self.assertEqual(second['pitch_reference_rad'],.03)

    def test_unknown_schema_is_rejected(self):
        bad=frame();bad['schema']=4
        with self.assertRaisesRegex(ValueError,'unsupported'):
            FrameAnalyzer().inspect(bad)

    def test_sequence_wrap(self):
        a=FrameAnalyzer();a.inspect(frame(seq=65535));r=a.inspect(frame(seq=0,frame_id=2,stamp=1_022_000_000,yaw=.01))
        self.assertEqual(r['adjacent'],1);self.assertEqual(r['yaw_jump'],0)

    def test_duplicate_and_backward_do_not_replace_history(self):
        for bad in [10,9]:
            a=FrameAnalyzer();a.inspect(frame(seq=10));r=a.inspect(frame(seq=bad,frame_id=2))
            self.assertEqual(r['sequence_order_error'],1)
            r=a.inspect(frame(seq=11,frame_id=2,stamp=1_022_000_000))
            self.assertEqual(r['adjacent'],1)

    def test_sequence_gap(self):
        a=FrameAnalyzer();a.inspect(frame());r=a.inspect(frame(seq=3,frame_id=3,stamp=1_022_000_000,yaw=2.4))
        self.assertEqual(r['sequence_gap'],1);self.assertEqual(r['adjacent'],0)

    def test_invalid_then_reacquisition(self):
        a=FrameAnalyzer();a.inspect(frame(valid=False));r=a.inspect(frame(seq=2,frame_id=2,stamp=1_022_000_000,yaw=2.4))
        self.assertEqual(r['acquisition'],1);self.assertEqual(r['adjacent'],0)

    def test_new_run(self):
        a=FrameAnalyzer();a.inspect(frame());r=a.inspect(frame(run='b',yaw=2.4))
        self.assertEqual(r['acquisition'],1);self.assertEqual(r['yaw_jump_count'],0)

    def test_pi_shortest_difference(self):
        a=FrameAnalyzer();a.inspect(frame(yaw=math.pi-.001))
        r=a.inspect(frame(seq=2,frame_id=2,stamp=1_022_000_000,yaw=-math.pi+.001))
        self.assertAlmostEqual(r['yaw_step_deg'],math.degrees(.002));self.assertEqual(r['yaw_jump'],0)

    def test_angle_jump_with_zero_derivatives(self):
        a=FrameAnalyzer();a.inspect(frame());r=a.inspect(frame(seq=2,frame_id=2,stamp=1_022_000_000,yaw=2.4))
        self.assertEqual(r['yaw_jump'],1);self.assertAlmostEqual(r['max_yaw_step_deg'],math.degrees(2.4))

    def test_acceleration_bound(self):
        a=FrameAnalyzer();a.inspect(frame());r=a.inspect(frame(seq=2,frame_id=2,stamp=1_022_000_000,speed=1.))
        self.assertEqual(r['speed_jump'],1)

    def test_expired_or_backward_clock_not_pass(self):
        for stamp in [900_000_000,1_041_000_000]:
            a=FrameAnalyzer();a.inspect(frame());r=a.inspect(frame(seq=2,frame_id=2,stamp=stamp,yaw=2.4))
            self.assertEqual(r['adjacent'],0);self.assertEqual(r['acquisition'],1)

    def test_missing_feedback_is_nan(self):
        r=FrameAnalyzer().inspect(frame());self.assertTrue(math.isnan(r['yaw_feedback_rad']))

    def test_reference_switch_and_clipping(self):
        f=frame();f['reference']=[[0.,0.],[.1,0.]];f['armor_indices']=[0,1]
        r=FrameAnalyzer().inspect(f)
        self.assertEqual(r['reference_switches'],1);self.assertEqual(r['initial_yaw_rate_clipped'],1)

    def test_strict_json_report(self):
        r=FrameAnalyzer().inspect(frame());text=json.dumps(clean_json(r),allow_nan=False)
        self.assertNotIn('NaN',text)


class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package=ROOT/'src/rm_serial_driver'
        with tempfile.TemporaryDirectory() as folder:
            exe=Path(folder)/'fixture'
            subprocess.run(['g++','-O2','-std=c++14','-Wall','-Wextra','-Werror',
                            '-I'+str(package/'include'),str(package/'test/test_mpc_diagnostics.cpp'),
                            str(package/'src/mpc_planner.cpp'),str(package/'src/crc.cpp'),'-o',str(exe)],check=True)
            p=subprocess.run([str(exe),'--frames'],capture_output=True,text=True,check=True)
        cls.frames=[json.loads(line) for line in p.stdout.splitlines()]
        cls.results=replay(cls.frames)

    def test_actual_cpp_pipeline_replay(self):
        self.assertEqual(len(self.frames),9);self.assertEqual(compare_frames(self.frames,self.results),[])

    def test_strings_nulls_and_missing_state(self):
        self.assertEqual(self.frames[0]['target']['id'],'armor"\\\n')
        self.assertIsNone(self.frames[7]['target']['x'])
        self.assertFalse(self.frames[0]['feedback']['motor_speed_available'])
        self.assertFalse(self.frames[0]['feedback']['imu_sample_age_available'])

    def test_tampered_wire_detected(self):
        bad=copy.deepcopy(self.frames);bad[0]['wire']['hex']='00'*38
        self.assertIn('wire_bytes',compare_frames(bad,self.results)[0]['fields'])

    def test_actual_solver_step_is_detected_without_changing_solver(self):
        inputs=[]
        for index,yaw in enumerate([0.,2.4]):
            f=copy.deepcopy(self.frames[0])
            f.update(frame_id=index+1,origin_steady_ns=1_000_000_000+index*22_000_000)
            f['target'].update(x=10*math.cos(yaw),y=10*math.sin(yaw),yaw=yaw,
                               radius_1=.2,radius_2=.2)
            f['wire'].update(sequence=index+1,host_ms=index*22)
            inputs.append(f)
        outputs=replay(inputs)
        analyzer=FrameAnalyzer()
        for source,output in zip(inputs,outputs):
            for key in ['reference','armor_indices','plan','wire','reason']:
                source[key]=output[key]
            row=analyzer.inspect(source)
        self.assertTrue(all(f['wire']['valid'] for f in outputs))
        self.assertAlmostEqual(outputs[1]['plan'][0]-outputs[0]['plan'][0],2.4,places=6)
        self.assertAlmostEqual(outputs[1]['plan'][2],0.,places=6)
        self.assertAlmostEqual(outputs[1]['plan'][4],0.,places=6)
        self.assertEqual(row['yaw_jump'],1)
        self.assertAlmostEqual(row['max_yaw_step_deg'],math.degrees(2.4),places=4)

    def test_pitch_cannot_wrap_by_two_pi(self):
        bad=copy.deepcopy(self.frames);bad[0]['reference'][0][1]+=2*math.pi
        self.assertIn('reference',compare_frames(bad,self.results)[0]['fields'])


class FeedbackReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package=ROOT/'src/rm_serial_driver'
        with tempfile.TemporaryDirectory() as folder:
            exe=Path(folder)/'fixture'
            subprocess.run(['g++','-O2','-std=c++14','-Wall','-Wextra','-Werror',
                            '-I'+str(package/'include'),str(package/'test/test_mpc_feedback_frames.cpp'),
                            str(package/'src/mpc_planner.cpp'),str(package/'src/crc.cpp'),'-o',str(exe)],check=True)
            p=subprocess.run([str(exe)],capture_output=True,text=True,check=True)
        cls.frames=[json.loads(line) for line in p.stdout.splitlines()]
        cls.results=replay(cls.frames)

    def test_feedback_origin_replays_with_control_history(self):
        self.assertEqual(len(self.frames),8)
        self.assertEqual(compare_frames(self.frames,self.results),[])
        self.assertTrue(all(f['schema']==2 for f in self.frames))
        self.assertTrue(self.frames[1]['previous_control'][0])
        self.assertTrue(any(abs(v)>0 for v in self.frames[1]['previous_control'][1:]))

    def test_target_step_does_not_move_initial_state(self):
        for f in self.frames:
            if f['plan'] is not None:
                self.assertEqual(f['plan'][:4],f['initial_state'])
                self.assertLessEqual(abs(f['wire']['state'][2]+.04*f['wire']['state'][4]),5+1e-7)
                self.assertLessEqual(abs(f['wire']['state'][3]+.04*f['wire']['state'][5]),.6+1e-7)
                self.assertEqual(len(set(f['armor_indices'])),1)

    def test_independent_axis_and_hold_bounds(self):
        from check_feedback_output import inspect
        self.assertEqual(inspect(self.frames)['errors'],[])

    def test_independent_checker_detects_pitch_and_speed_errors(self):
        from check_feedback_output import inspect
        bad=copy.deepcopy(self.frames)
        bad[1]['initial_state'][1]+=1.
        bad[1]['plan'][1]+=1.
        bad[2]['plan'][4]=21.
        reasons=[x['reason'] for x in inspect(bad)['errors']]
        self.assertIn('state_angle_step',reasons)
        self.assertIn('packet_hold_bounds',reasons)

    def test_warmup_stale_and_loss_are_explicit(self):
        self.assertEqual(self.frames[3]['reason'],'feedback_velocity_warmup')
        self.assertEqual(self.frames[4]['reason'],'stale_target')
        self.assertEqual(self.frames[5]['reason'],'no_tracking_target')
        self.assertTrue(all(not self.frames[i]['wire']['valid'] for i in [3,4,5]))



class ReferenceReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package=ROOT/'src/rm_serial_driver'
        with tempfile.TemporaryDirectory() as folder:
            exe=Path(folder)/'fixture'
            subprocess.run(['g++','-O2','-std=c++14','-Wall','-Wextra','-Werror',
                            '-I'+str(package/'include'),str(package/'test/test_mpc_reference_frames.cpp'),
                            str(package/'src/mpc_planner.cpp'),str(package/'src/crc.cpp'),'-o',str(exe)],check=True)
            p=subprocess.run([str(exe)],capture_output=True,text=True,check=True)
            held=subprocess.run([str(exe),'--hold-los'],capture_output=True,text=True,check=True)
        cls.frames=[json.loads(line) for line in p.stdout.splitlines()]
        cls.hold_frames=[json.loads(line) for line in held.stdout.splitlines()]
        cls.results=replay(cls.frames)

    def test_held_los_actual_cpp_frames_replay_exactly(self):
        self.assertEqual(len(self.hold_frames),96)
        self.assertTrue(all(f['config']['los_hold_tracked_armor'] for f in self.hold_frames))
        self.assertEqual(compare_frames(self.hold_frames,replay(self.hold_frames)),[])

    def test_held_los_only_tracks_current_plate_in_each_horizon(self):
        for f in self.hold_frames:
            if f['reference']:
                self.assertEqual(set(f['armor_indices']),{0})
                self.assertTrue(all(ref==f['reference'][0] for ref in f['reference']))

    def test_held_los_preserves_revoke_and_reference_bounds(self):
        from check_feedback_output import inspect
        self.assertEqual(inspect(self.hold_frames)['errors'],[])
        for i in [50,60,70]:self.assertFalse(self.hold_frames[i]['wire']['valid'])

    def test_schema3_cpp_frames_are_recordable(self):
        analyzer=FrameAnalyzer()
        rows=[analyzer.inspect(f) for f in self.frames]
        self.assertEqual(len(rows),96)
        for f,row in zip(self.frames,rows):
            self.assertEqual(row['sequence'],f['wire']['sequence'])
            self.assertEqual(bool(row['valid']),f['wire']['valid'])
            if f['wire']['valid']:
                self.assertEqual(row['yaw_command_rad'],f['wire']['state'][0])
                self.assertEqual(row['pitch_command_rad'],f['wire']['state'][1])

    def test_schema3_exact_wire_replay(self):
        self.assertEqual(len(self.frames),96)
        self.assertTrue(all(f['schema']==3 for f in self.frames))
        self.assertEqual(compare_frames(self.frames,self.results),[])

    def test_counterfactual_uses_same_reference_history_as_fixture(self):
        self.assertEqual(compare_frames(self.frames,replay(self.frames,replan_reference=True)),[])

    def test_reference_moves_while_measured_motor_stays_fixed(self):
        self.assertTrue(all(f['initial_state'] in ([.1,-.06,0,0],None) for f in self.frames))
        self.assertGreater(abs(self.frames[19]['plan'][0]-.1),.02)
        self.assertGreater(abs(self.frames[19]['plan'][1]+.06),.02)

    def test_loss_warmup_expiry_and_long_gap_reseed_from_measurement(self):
        for i in [0,51,61,71,80]:
            self.assertFalse(self.frames[i]['reference_carried'])
            self.assertEqual(self.frames[i]['reference_initial'],self.frames[i]['initial_state'])
        for i in [50,60,70]:self.assertFalse(self.frames[i]['wire']['valid'])

    def test_reference_bounds_and_history_independently_checked(self):
        from check_feedback_output import inspect
        self.assertEqual(inspect(self.frames)['errors'],[])
        bad=copy.deepcopy(self.frames)
        bad[4]['reference_initial'][0]+=.1
        bad[4]['plan'][0]+=.1
        reasons=[x['reason'] for x in inspect(bad)['errors']]
        self.assertIn('reference_seed_history_mismatch',reasons)

if __name__=='__main__':
    unittest.main(verbosity=2)
