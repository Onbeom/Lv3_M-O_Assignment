#!/usr/bin/env python3
"""Copy and hash a blocked review candidate. Never connects to or installs on Pi."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import shutil

FILES=('pi_all.launch.py','pi_exec_cont.py','pi_cam_relay.py','pi_arm_exec.py','pi_pick_ik.py','arm_ik.py','arm_r6_safety.py','orbit_protocol.py','orbit_capture_ros.py','orbit_capture_adapter.py','orbit_capture_model.py','orbit_r6_rig.py','nominal_urdf_fk.py','capture_products.py','pick_r6_guard.py','arm_frames.py','joint_frames_relay.py','r6_launch_guard.py','orbit_capture_contract.py','opencr_readonly.py','opencr_torque_release.py','r6_pose_operator.py')


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stage(source,out):
    source=Path(source).resolve(strict=True);out=Path(out)
    snapshots={}
    for name in FILES:
        p=source/name
        if not p.is_file() or p.is_symlink():raise ValueError('expected regular source '+name)
        ast.parse(p.read_text());snapshots[name]=digest(p)
    out.mkdir(parents=True,exist_ok=False);records=[]
    for name in FILES:
        original=source/name;target=out/name;shutil.copyfile(original,target)
        if digest(target)!=snapshots[name] or digest(original)!=snapshots[name]:raise ValueError('copy/source changed')
        records.append(dict(name=name,sha256=snapshots[name],bytes=target.stat().st_size))
    sdk_record=Path(__file__).resolve().parents[2]/'artifacts/r6_overlay_candidate_v3/pi_installed_audit.json'
    sdk_bytes=json.dumps(json.loads(sdk_record.read_text())['sdk_source_sha256'],sort_keys=True,indent=2).encode()
    (out/'reviewed_sdk_sources.json').write_bytes(sdk_bytes)
    overlay_path=Path(__file__).resolve().parents[2]/'artifacts/r6_overlay_candidate_v3/reviewed_overlay_record.json'
    overlay_bytes=overlay_path.read_bytes();(out/'reviewed_overlay.json').write_bytes(overlay_bytes)
    tree=ast.parse((source/'pi_arm_exec.py').read_text());defaults={}
    for n in tree.body:
        if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='PARAMS' for t in n.targets):defaults=ast.literal_eval(n.value)
    manifest=dict(status='blocked_review_candidate',deploy_allowed=False,ssh_executed=False,files=records,auxiliary_files=[dict(name='reviewed_sdk_sources.json',sha256=hashlib.sha256(sdk_bytes).hexdigest()),dict(name='reviewed_overlay.json',sha256=hashlib.sha256(overlay_bytes).hexdigest())],
        source_directory=str(source),auto_home_default=defaults.get('auto_home'),
        coordinate_frame_profile='r6-logical-v2',
        local_candidate=dict(r6_default_auto_home=False,arm_motion_default=False,calibration_default=False,orbit_transport='implemented_pending_completion_review',physical_profile_available=False),
        blockers=['R6 named travel/ready/reach raw targets and swept paths not verified',
                  'Current Pi calibration/raw joints/SDK TF and new body mask not verified',
                  'Actual Pi home files are old; local R6 executor has no fallback/clamp/auto-home but is not deployed',
                  'Controller IO warning cause-specific physical measurement remains pending',
                  'Semantic product/verified carry mission not yet connected to production transport',
                  'Pi command/cancel/probe protocol1 local patch not yet deployed/physically tested'],
        omitted=['legacy PC /cmd_vel publishers','historical arm_poses.json','driver install/overlay/relaunch','physical motion'],
        rollback='This candidate is inactive: do not deploy or launch it. Original source files are unchanged.',
        physical_profile='Never manufacture verified flags or copy old self_mask into an approved R6 profile.')
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2));return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source');p.add_argument('out');a=p.parse_args();r=stage(a.source,a.out);print(json.dumps(dict(status=r['status'],files=len(r['files']),deploy_allowed=r['deploy_allowed']),indent=2))
