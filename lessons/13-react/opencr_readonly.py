#!/usr/bin/env python3
"""Read-only OpenCR register probe. Default inspect. No ROS/torque/goal/heartbeat API.
Opening the serial port and READ TxRx still require separate physical-step review.
"""
import argparse
import fcntl
import importlib.util
import json
import math
import os
from pathlib import Path
import termios
import time

ALLOW={10:4,16:1,148:1,149:1,199:1,224:4,228:4,232:4,236:4,240:4}

def tick_radian(tick):
    if type(tick) is not int:raise ValueError('signed integer tick required')
    return (tick-2048)*math.pi/2048.

def serial_users(device):
    resolved=Path(device).resolve();users=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name)==os.getpid():continue
        try:fds=list((proc/'fd').iterdir())
        except (OSError,PermissionError):continue
        for fd in fds:
            try:
                if fd.resolve()==resolved:users.append(int(proc.name));break
            except OSError:continue
    return sorted(set(users))

class Registers:
    def __init__(self,port,packet):self.port,self.packet=port,packet
    def read(self,address,length):
        if type(address) is not int or type(length) is not int or ALLOW.get(address)!=length:raise ValueError('READ address/length not allowlisted')
        data,comm,error=self.packet.readTxRx(self.port,200,address,length)
        if comm!=0 or error!=0:raise RuntimeError('READ transport/status error '+str((address,comm,error)))
        if not isinstance(data,(list,tuple)) or len(data)!=length or any(type(v) is not int or not 0<=v<=255 for v in data):raise ValueError('truncated/invalid register response')
        return int.from_bytes(bytes(data),'little',signed=address>=224)
    def sample(self):
        values={a:self.read(a,n) for a,n in ALLOW.items()}
        if values[16]!=1 or values[148]!=1:raise RuntimeError('manipulator/wheels disconnected; no position fallback')
        if values[149] not in (0,1) or values[199] not in (0,1):raise ValueError('invalid torque flag')
        ticks=[values[a] for a in (224,228,232,236)]
        return dict(firmware_millis=values[10],wheel_torque=values[149],arm_torque=values[199],joint_ticks=ticks,
            raw_joints=[tick_radian(v) for v in ticks],gripper_tick=values[240],gripper_m=tick_radian(values[240])*(-.015),
            received_monotonic=time.monotonic(),motor_feedback_freshness_verified=False)

def exclusive(port,enable):
    fd=port.ser.fileno()
    if enable:
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB);fcntl.ioctl(fd,termios.TIOCEXCL)
    else:fcntl.ioctl(fd,termios.TIOCNXCL)

def probe(sdk,device,samples=3,users=serial_users,lock=exclusive,sleep=time.sleep):
    if type(samples) is not int or not 2<=samples<=3:raise ValueError('2..3 samples only')
    if users(device):raise RuntimeError('serial device already in use')
    port=None;locked=False;rows=[];errors=[];original=None
    try:
        port=sdk.PortHandler(device)
        if not port.setBaudRate(1000000):raise RuntimeError('serial open/baud failed')
        lock(port,True);locked=True
        if users(device):raise RuntimeError('competing serial user after open')
        registers=Registers(port,sdk.PacketHandler(2.0))
        for i in range(samples):
            row=registers.sample()
            if rows:
                delta=(row['firmware_millis']-rows[-1]['firmware_millis'])%(2**32)
                if not 0<delta<2000:raise RuntimeError('firmware clock not advancing consistently')
            rows.append(row)
            if i+1<samples:sleep(.1)
    except BaseException as exc:original=repr(exc)
    finally:
        if port is not None:
            if locked:
                try:lock(port,False)
                except Exception as exc:errors.append('serial unlock: '+repr(exc))
            try:port.closePort()
            except Exception as exc:errors.append('serial close: '+repr(exc))
    return dict(status='read_complete' if original is None and not errors else 'failed',samples=rows,original_error=original,cleanup_errors=errors,
        actuator_write_api_calls=0,ROS_nodes_started=0,motor_feedback_freshness_verified=False,
        note='Firmware loop progress and successful register receipt do not prove a new physical motor measurement.')

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--read',action='store_true');p.add_argument('--device',default='/dev/opencr');a=p.parse_args(argv)
    if not a.read:
        spec=importlib.util.find_spec('dynamixel_sdk')
        print(json.dumps(dict(mode='inspect',sdk=spec.origin if spec else None,serial_users=serial_users(a.device),port_opened=False),indent=2));return 0
    import dynamixel_sdk
    result=probe(dynamixel_sdk,a.device);print(json.dumps(result,indent=2));return 0 if result['status']=='read_complete' else 2
if __name__=='__main__':raise SystemExit(main())
