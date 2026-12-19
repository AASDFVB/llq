#!/usr/bin/env python3
"""Disabled-only real feedback visualization. Explicit zero-MIT authorization required.
No LeaderStatus authority, no controller, no FC/FD/FE/FB. Isolated DDS domain 88.
"""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
import yaml
import serial
from serial.tools import list_ports
from capture_zero import crc8


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--authorize-zero-mit', action='store_true')
    ap.add_argument('--profile', required=True)
    ap.add_argument('--seconds', type=float, default=600.)
    a = ap.parse_args()
    if not a.authorize_zero_mit: ap.error('explicit authorization required')
    if not 0 < a.seconds <= 1800: ap.error('duration must be (0,1800] seconds')
    cfg = yaml.safe_load(Path(a.profile).read_text())
    device = os.path.realpath(cfg['device'])
    ps = [p for p in list_ports.comports() if os.path.realpath(p.device)==device]
    if len(ps)!=1 or (ps[0].vid,ps[0].pid)!=(0x2e88,0x4603):
        raise RuntimeError('Damiao device identity mismatch')
    st = os.stat(device); key=f'serial:{os.major(st.st_rdev)}:{os.minor(st.st_rdev)}'
    h=14695981039346656037
    for b in key.encode(): h=((h^b)*1099511628211)&((1<<64)-1)
    lock=open(f'/tmp/dual_arm_leader_{h:016x}.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    os.environ['ROS_DOMAIN_ID']='88'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY',None)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    s=None; proc=None; node=None
    rclpy.init()
    try:
        node=Node('disabled_leader_visualizer')
        pub=node.create_publisher(JointState,'/leader/joint_states',10)
        s=serial.Serial(device,2000000,timeout=.002,write_timeout=.05,exclusive=True)
        fcntl.ioctl(s.fileno(),0x540c)
        if s.write(bytes([0x55,5,0,0xaa,0x55]))!=5: raise RuntimeError('adapter config write failed')
        time.sleep(.2);s.reset_input_buffer()
        frames=[]
        for j in cfg['joints']:
            f=bytearray(b'\x55\xaa\x1e\x03')+struct.pack('<II',1,10)+b'\x00'+struct.pack('<I',j['motor_id'])
            f+=bytes([0,8,0,0])+bytes.fromhex('8000800000000800')+b'\x00';f[-1]=crc8(f)
            frames.append(f)
        rows=[None]*7; ages=[0.]*7;buf=bytearray();start=time.monotonic();next_tx=start
        proc=subprocess.Popen(['ros2','launch','dual_arm_bringup','display.launch.py','gui:=false'],start_new_session=True)
        print('Real disabled-only RViz domain88; 20Hz zero-MIT; expires in',a.seconds,'seconds',flush=True)
        shown=False
        while rclpy.ok() and time.monotonic()-start<a.seconds:
            now=time.monotonic()
            if proc.poll() is not None: raise RuntimeError('display launch exited')
            if now>=next_tx:
                # No catch-up bursts.
                next_tx=now+.05
                for f in frames:
                    if s.write(f)!=len(f): raise RuntimeError('partial CAN command write')
            buf.extend(s.read(2048))
            while len(buf)>=16:
                if buf[0]!=0xaa or buf[1]!=0x11 or buf[15]!=0x55:
                    del buf[0];continue
                f=bytes(buf[:16]);del buf[:16];can=struct.unpack_from('<I',f,3)[0];d=f[7:15]
                for i,j in enumerate(cfg['joints']):
                    if can!=j['feedback_id'] or (d[0]&15)!=j['motor_id']:continue
                    if d[0]>>4!=0:raise RuntimeError(f'{j["name"]} ERR={d[0]>>4}: not disabled, stop TX')
                    q=((d[1]<<8)|d[2])/65535*2*j['p_max']-j['p_max']
                    rows[i]=j['direction']*j['scale']*q+j['offset'];ages[i]=time.monotonic()
            now=time.monotonic()
            stale = [f'{j["name"]}(motor_id={j["motor_id"]}, age={now-t:.3f}s)'
                     for j,t in zip(cfg['joints'],ages) if now-t>.2]
            if now-start>1 and stale:
                raise RuntimeError('feedback stale; stop TX: '+', '.join(stale))
            if all(q is not None for q in rows) and all(now-t<=.2 for t in ages):
                msg=JointState();msg.header.stamp=node.get_clock().now().to_msg()
                msg.name=[j['name'] for j in cfg['joints']];msg.position=rows.copy();pub.publish(msg)
                if not shown:print('All seven axes valid; calibrated radians:',rows,flush=True);shown=True
            rclpy.spin_once(node,timeout_sec=.002)
    except KeyboardInterrupt:
        pass
    finally:
        if s is not None:s.close()
        lock.close()
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:proc.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        print('Visualization stopped. No enable/disable/zero/reset special command sent.',flush=True)


if __name__=='__main__':main()
