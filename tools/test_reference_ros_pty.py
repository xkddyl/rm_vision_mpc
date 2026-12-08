#!/usr/bin/env python3
"""Actual ROS serial node on an isolated domain and PTY, never real USB/motors."""
import json
import math
import os
import pty
import signal
import struct
import subprocess
import time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from auto_aim_interfaces.msg import Target

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'logs/servo-reference-20261203'

def crc(data):
    value=0xffff
    for byte in data:
        value^=byte
        for _ in range(8):value=(value>>1)^0x8408 if value&1 else value>>1
    return value

def case(enabled, feedback_gap=False, hold_los=False):
    master,slave=pty.openpty();port=os.ttyname(slave)
    assert port.startswith('/dev/pts/')
    os.set_blocking(master,False)
    name='held-los' if hold_los else 'recovery' if feedback_gap else 'progression' if enabled else 'baseline'
    binary=ROOT/'install/servo_stage/rm_serial_driver/lib/rm_serial_driver/rm_serial_driver_node'
    command=[str(binary),'--ros-args','-r','__node:=serial_driver',
             '--params-file',str(ROOT/'src/rm_vision_bringup/config/node_params.yaml'),
             '-p','device_name:='+port,'-p','mpc.reference_progression:='+str(enabled).lower(),
             '-p','diagnostics.mpc_frame:=true','-p','aim.reference_mode:=line_of_sight',
             '-p','aim.los_hold_tracked_armor:='+str(hold_los).lower()]
    log=(OUT/('pty-'+name+'.log')).open('wb')
    child=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('isolated_reference_test')
    publisher=node.create_publisher(Target,'/tracker/target',10)
    frames=[]
    node.create_subscription(String,'/serial_driver/mpc_frame',lambda m:frames.append(json.loads(m.data)),qos_profile_sensor_data)
    feedback=struct.pack('<BB6h',0x5a,0,0,0,0,0,0,0)
    feedback+=struct.pack('<H',crc(feedback))
    start=time.monotonic();next_feedback=next_target=0.;buffer=b'';wire=[]
    try:
        while time.monotonic()-start<5:
            now=time.monotonic()
            if child.poll() is not None:raise RuntimeError('serial node exited early')
            if now>=next_feedback and not (feedback_gap and 2<now-start<2.15):
                os.write(master,feedback);next_feedback=now+.01
            if now>=next_target:
                target=Target();target.header.stamp=node.get_clock().now().to_msg();target.header.frame_id='odom'
                target.tracking=True;target.id='3';target.armors_num=4
                target.position.x=3.;target.position.y=.6;target.position.z=.3
                target.radius_1=.12;target.radius_2=.26
                if hold_los:
                    phase=2*(now-start);target.yaw=phase;target.v_yaw=2.
                    target.position.x=3.+.12*math.cos(phase)
                    target.position.y=.6+.12*math.sin(phase)
                    target.velocity.x=-.24*math.sin(phase)
                    target.velocity.y=.24*math.cos(phase)
                publisher.publish(target);next_target=now+.022
            try:buffer+=os.read(master,65536)
            except BlockingIOError:pass
            while len(buffer)>=38:
                pos=buffer.find(b'\xa6')
                if pos<0:buffer=b'';break
                buffer=buffer[pos:]
                if len(buffer)<38:break
                frame=buffer[:38]
                if crc(frame[:-2])!=int.from_bytes(frame[-2:],'little'):
                    buffer=buffer[1:];continue
                wire.append(frame);buffer=buffer[38:]
            rclpy.spin_once(node,timeout_sec=.001)
            time.sleep(.001)
    finally:
        os.killpg(child.pid,signal.SIGINT)
        try:child.wait(timeout=5)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown();os.close(master);os.close(slave);log.close()
    if feedback_gap:
        lost=False;recovered=False
        for f in frames:
            if f['reason']=='feedback_transport_stale':lost=True
            if lost and f['wire']['valid'] and not f.get('reference_carried',True):
                assert f['reference_initial']==f['initial_state']
                recovered=True
        assert lost and recovered,'Reference must reset after feedback interruption'
    valid=[f for f in frames if f['wire']['valid']]
    raw_valid=[b for b in wire if b[1]==1]
    (OUT/('pty-'+name+'.jsonl')).write_text(''.join(json.dumps(f)+'\n' for f in frames))
    result={'enabled':enabled,'held_los':hold_los,'feedback_gap_test':feedback_gap,'domain':117,'fake_port':port,'frames':len(frames),'valid_frames':len(valid),
            'wire_frames':len(wire),'valid_wire_frames':len(raw_valid),
            'max_yaw_reference_rad':max((abs(f['plan'][0]) for f in valid),default=0),
            'actual_feedback_yaw_rad':0.0,'physical_hardware_used':False}
    assert len(valid)>30 and len(raw_valid)>30,result
    assert all(f['feedback']['rpy'][2]==0 for f in valid),result
    assert all(f['config']['los_hold_tracked_armor']==hold_los for f in frames)
    if hold_los:
        for f in valid:
            assert set(f['armor_indices'])=={0}
            assert all(ref==f['reference'][0] for ref in f['reference'])
            assert abs(f['reference'][0][0]-math.atan2(.6,3.))<1e-9

    if enabled:assert result['max_yaw_reference_rad']>.08,result
    else:assert result['max_yaw_reference_rad']==0,result
    return result

def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='117','Run in isolated ROS_DOMAIN_ID=117'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1','Use loopback only'
    OUT.mkdir(exist_ok=True)
    result=[case(False),case(True),case(True,feedback_gap=True),case(True,hold_los=True)]
    (OUT/'ros-pty-los-hold-results.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
if __name__=='__main__':main()
