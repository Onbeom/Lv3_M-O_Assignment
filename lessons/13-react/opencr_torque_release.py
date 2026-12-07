#!/usr/bin/env python3
"""Separate, explicit supported-robot TORQUE OFF only. No ON/goal/zero/heartbeat API.
Local implementation requires completed review before issuing real hardware commands.
"""
import json
from opencr_readonly import Registers,serial_users,exclusive


def release(sdk,device,supported=False,users=serial_users,lock=exclusive):
    if supported is not True:raise ValueError('explicit physical support confirmation required')
    if users(device):raise RuntimeError('serial device in use')
    port=None;locked=False;original=None;cleanup=[];writes=[];before=None;after=None
    try:
        port=sdk.PortHandler(device)
        if not port.setBaudRate(1000000):raise RuntimeError('serial open/baud failed')
        lock(port,True);locked=True
        if users(device):raise RuntimeError('competing serial user')
        packet=sdk.PacketHandler(2.0);registers=Registers(port,packet)
        before={a:registers.read(a,1) for a in (149,199)}
        # Each OFF request at most once; uncertainty cancels every subsequent request.
        for address in (149,199):
            row=dict(address=address,value=0,acknowledged=False);writes.append(row)
            try:
                comm,error=packet.write1ByteTxRx(port,200,address,0)
                row.update(acknowledged=comm==0 and error==0,comm=comm,error=error)
                if comm!=0 or error!=0:raise TimeoutError('OFF response uncertain; stop all further communications')
            except TimeoutError as exc:
                row['exception']=repr(exc);raise
            except Exception as exc:
                row['exception']=repr(exc);raise
        after={a:registers.read(a,1) for a in (149,199)}
    except BaseException as exc:original=repr(exc)
    finally:
        if port is not None:
            if locked:
                try:lock(port,False)
                except Exception as exc:cleanup.append('unlock: '+repr(exc))
            try:port.closePort()
            except Exception as exc:cleanup.append('close: '+repr(exc))
    confirmed=original is None and not cleanup and len(writes)==2 and all(r['acknowledged'] for r in writes) and after=={149:0,199:0}
    return dict(status='torque_off_confirmed' if confirmed else 'partial_or_failed',before=before,after=after,writes=writes,
        manual_reposition_allowed=confirmed,original_error=original,cleanup_errors=cleanup,torque_on_requests=0,goal_requests=0)
