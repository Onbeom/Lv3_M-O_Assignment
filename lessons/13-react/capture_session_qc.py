#!/usr/bin/env python3
"""Offline capture integrity/coverage audit. Never labels images or starts ROS/robots."""
import argparse,hashlib,json,math
from pathlib import Path
from PIL import Image


def audit(folder):
    folder=Path(folder).expanduser().resolve();problems=[];warnings=[];rows=[]
    session=json.loads((folder/'session.json').read_text())
    completion_path=folder/'completion.json'
    completion=json.loads(completion_path.read_text()) if completion_path.is_file() else None
    lines=(folder/'frames.jsonl').read_text().splitlines(keepends=True)
    for index,line in enumerate(lines):
        if not line.strip():continue
        if index==len(lines)-1 and not line.endswith('\n') and completion is None:
            warnings.append('active_manifest_tail_pending');continue
        try:rows.append(json.loads(line))
        except ValueError:problems.append('manifest_JSON_invalid:'+str(index+1))
    if not rows:problems.append('zero_frames')
    if not isinstance(session.get('split_group'),str) or not session['split_group']:problems.append('split_group_missing')
    if completion is None:problems.append('completion_missing_or_capture_still_running')
    elif completion.get('exit_code')!=0 or completion.get('reason')!='lap_complete' or completion.get('cleanup_errors') or completion.get('observed_base_stop') is not True:problems.append('capture_not_successfully_finalized')
    if completion is not None and completion.get('saved_frames')!=len(rows):problems.append('completion_frame_count_mismatch')
    previous=None;hashes=set();bins=set();ids=set();session_ids=set();keys=[]
    for row in rows:
        identity=row.get('id')
        if not isinstance(identity,str) or not identity.isdigit() or identity in ids:raise ValueError('unsafe/duplicate frame ID')
        ids.add(identity)
        t=row.get('rgb_stamp');depth=row.get('depth_stamp')
        if type(t) not in (int,float) or type(depth) not in (int,float) or not math.isfinite(t) or not math.isfinite(depth) or abs(t-depth)>.08:problems.append(identity+':timestamp_sync')
        else:
            if previous is not None and t<=previous:problems.append(identity+':nonmonotonic_RGB')
            previous=t
        joints=row.get('joints')
        if row.get('joints_status')!='matched' or not isinstance(joints,dict) or any(type(joints.get(n)) not in (int,float) or not math.isfinite(joints[n]) for n in ('joint1','joint2','joint3','joint4')):problems.append(identity+':joint_sync_missing_or_nonfinite')
        control=row.get('session')
        if not isinstance(control,str) or not control or len(control)>80:problems.append(identity+':control_session_missing')
        else:session_ids.add(control)
        for suffix in ('_rgb.png','_depth.png'):
            image=folder/(identity+suffix)
            if image.is_symlink() or not image.is_file():problems.append(identity+':missing_or_symlink'+suffix)
            else:
                try:
                    with Image.open(image) as im:
                        if im.format!='PNG' or im.size!=(row.get('width'),row.get('height')):raise ValueError('image format/size mismatch')
                        if (suffix=='_rgb.png' and im.mode!='RGB') or (suffix=='_depth.png' and im.mode not in ('I','I;16')):raise ValueError('image mode mismatch')
                        im.verify()
                except Exception as exc:problems.append(identity+':invalid_image:'+str(exc))
                if suffix=='_rgb.png':hashes.add(hashlib.sha256(image.read_bytes()).hexdigest())
        kv=row.get('key_view')
        if kv is not None:keys.append((identity,kv))
        command=row.get('command',{});angle=command.get('progress_rad')
        if type(angle) in (int,float) and math.isfinite(angle):bins.add(min(7,max(0,int(angle/(2*math.pi)*8))))
        if row.get('target_annotation')!='scene_original_no_bbox_or_mask':warnings.append(identity+':annotation_status_requires_review')
    if len(session_ids)>1:problems.append('mixed_control_sessions')
    if session.get('control_session') is not None and session_ids!={session['control_session']}:problems.append('session_header_control_mismatch')
    if rows and len(hashes)<len(rows)*.25:warnings.append('many_identical_RGB_frames')
    if len(bins)<8:warnings.append('incomplete_eight_sector_view_coverage')
    n_key=session.get('key_views');key_summary=None
    if n_key is not None:
        idx=[k for _,k in keys]
        if type(n_key) is not int or not 1<=n_key<=360 or any(type(k) is not int or not 0<=k<n_key for k in idx):problems.append('key_view_invalid')
        else:
            if idx!=sorted(set(idx)):problems.append('key_view_duplicate_or_nonmonotonic')
            missing=sorted(set(range(n_key))-set(idx))
            if missing:problems.append('key_view_missing:'+','.join(map(str,missing)))
            key_summary=dict(expected=n_key,marked=len(set(idx)),missing=missing,frames={str(k):i for i,k in keys})
    return dict(status='integrity_pass' if not problems else 'incomplete_or_failed',frames=len(rows),unique_RGB=len(hashes),view_sectors=sorted(bins),
        problems=problems,warnings=warnings,training_eligible=False,annotation_required=True,key_views=key_summary,item=session.get('item'),
        split_group=session.get('split_group'),control_sessions=sorted(session_ids),
        split_rule='Keep ALL neighboring frames and derived crops from this run in ONE split. No train/eval mixing.',
        note='Integrity/coverage alone does not certify object visibility, blur, labels, masks or physical calibration.')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder');p.add_argument('--out');a=p.parse_args();r=audit(a.folder)
    if a.out:
        output=Path(a.out)
        if output.exists():raise FileExistsError('preserve previous QC')
        output.write_text(json.dumps(r,indent=2))
    print(json.dumps(r,indent=2));raise SystemExit(0 if r['status']=='integrity_pass' else 2)
