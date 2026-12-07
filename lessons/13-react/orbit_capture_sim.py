#!/usr/bin/env python3
"""Offline simulation only. No ROS and no robot commands."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
from orbit_capture_model import Orbit,SimRig,Snapshot,wrap


def simulate(optical_depth,direction):
    height,target_height,arm=.20,.08,.15
    dz=height-target_height
    if not math.isfinite(optical_depth) or optical_depth<=abs(dz):raise ValueError('depth incompatible with this illustrative camera/target height')
    radius=math.sqrt(optical_depth**2-dz**2)+arm
    rig=SimRig(math.asin(dz/optical_depth),arm_length=arm,height=height,yaw_bias=-.7563)
    target=np.array([0.,0.,target_height]);base=(-radius,0.,0.);q=(.7563,0,0,0)
    policy=Orbit(rig,direction=direction,calibration_verified=True)
    trace=[];result=None
    for i in range(5000):
        eye,rotation,_,_=rig.pose(base,q);point=(target-eye)@rotation
        snapshot=Snapshot(i*.1,base,q,eye,rotation,point,'single-product',dict.fromkeys(['target','depth','tf','odom','scan'],0),np.empty((0,2)))
        result=policy.update(snapshot)
        trace.append(dict(t=i*.1,base=list(base),q=list(q),camera=eye.tolist(),optical_depth=float(point[2]),**result))
        if result['state']=='stop':break
        x,y,yaw=base;v,w=result['vx'],result['wz'];dt=.1
        if abs(w)>1e-9:base=(x+v/w*(math.sin(yaw+w*dt)-math.sin(yaw)),y-v/w*(math.cos(yaw+w*dt)-math.cos(yaw)),wrap(yaw+w*dt))
        else:base=(x+v*dt*math.cos(yaw),y+v*dt*math.sin(yaw),yaw)
        q=tuple(result['joints'])
    return dict(simulation_only=True,physical_R6_verified=False,
                assumptions=dict(camera_height=height,target_height=target_height,arm_length=arm,pivot=[0,0],camera_yaw_bias=-.7563),
                initial_optical_z=optical_depth,derived_base_radius=radius,direction=direction,
                final_reason=result['reason'],trace=trace)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--optical-depth',type=float,required=True)
    ap.add_argument('--direction',choices=['ccw','cw'],default='ccw')
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    data=simulate(a.optical_depth,1 if a.direction=='ccw' else -1)
    (a.out/'trace.json').write_text(json.dumps(data,indent=1))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    trace=data['trace'];base=np.array([s['base'] for s in trace]);eye=np.array([s['camera'] for s in trace]);t=np.array([s['t'] for s in trace])
    fig,axes=plt.subplots(1,2,figsize=(10,4))
    axes[0].plot(base[:,0],base[:,1],label='base');axes[0].plot(eye[:,0],eye[:,1],label='camera')
    axes[0].scatter([0],[0],label='initial target estimate');axes[0].set_aspect('equal');axes[0].legend();axes[0].set_xlabel('X m');axes[0].set_ylabel('Y m')
    axes[1].plot(t,[s['optical_depth'] for s in trace],label='optical Z depth');axes[1].axhline(data['initial_optical_z'],color='k',linestyle='--',label='start depth')
    axes[1].set_xlabel('time s');axes[1].set_ylabel('metres');axes[1].legend()
    fig.suptitle('Offline illustrative orbit + arm gaze; not a real robot trajectory')
    fig.tight_layout();fig.savefig(a.out/'orbit.png',dpi=150)
    print(json.dumps({k:v for k,v in data.items() if k!='trace'}))
    return 0 if data['final_reason']=='lap_complete' else 2


if __name__=='__main__':raise SystemExit(main())
