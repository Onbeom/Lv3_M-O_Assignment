#!/usr/bin/env python3
"""Prepare local-only description/bringup source overlay preserving observed Pi settings.
No SSH, git mutation, build, activation, motor or ROS node operations.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

DESC='turtlebot3_manipulation_description';BRINGUP='turtlebot3_manipulation_bringup'
CONTROL=DESC+'/ros2_control/turtlebot3_manipulation_system.ros2_control.xacro'
YAML=BRINGUP+'/config/hardware_controller_manager.yaml'
TOOLS=('tools/teleop','tools/gpu_inputs','tools/gpu_h264')

def sha(raw):return hashlib.sha256(raw).hexdigest()
def hardware(text):
    start=text.index('<hardware>');end=text.index('</hardware>',start)+len('</hardware>');block=text[start:end]
    if 'turtlebot3_manipulation_hardware/TurtleBot3ManipulationSystemHardware' not in block or 'opencr_usb_port' not in block:raise ValueError('first hardware block is not expected real/fake hardware branch')
    return start,end,block

def initial_state(text):
    root=ET.fromstring(text);values=[]
    for entity in root.iter():
        if entity.tag not in ('joint','sensor'):continue
        for state in entity.findall('state_interface'):
            for p in state.findall('param'):
                if p.get('name')=='initial_value':values.append((entity.tag,entity.get('name'),state.get('name'),p.text))
    return sorted(values)

def observed(inputs,suffix):
    rows=[(key,row) for key,row in inputs['files'].items() if '/install/' in key and key.endswith(suffix)]
    if len(rows)!=1:raise ValueError('one installed source required for '+suffix)
    path,row=rows[0];raw=row['text'].encode()
    if sha(raw)!=row['sha256']:raise ValueError('observed input SHA mismatch')
    return path,row['text'],row['sha256']

def prepare(root,inputs,out,paths):
    root=Path(root).resolve();out=Path(out)
    _,old_control,control_sha=observed(inputs,CONTROL.split('/',1)[1])
    yaml_path,old_yaml,yaml_sha=observed(inputs,YAML.split('/',1)[1])
    original=(root/CONTROL).read_text();a,b,_=hardware(original);_,_,old_block=hardware(old_control)
    merged=original[:a]+old_block+original[b:]
    if initial_state(merged)!=initial_state(old_control):raise ValueError('Pi initialization differences require explicit review')
    if not all(token in merged for token in ('0.25 if floor_pick','1.12 if floor_pick','0.35 if floor_pick')):raise ValueError('missing R6 control limits')
    files=[]
    for name in sorted(set(paths)|set(TOOLS)):
        if not (name.startswith(DESC+'/') or name.startswith(BRINGUP+'/') or name in TOOLS):raise ValueError('unexpected package/file')
        p=root/name
        if not p.is_file() or p.is_symlink() or not p.resolve().is_relative_to(root):raise ValueError('regular in-root source required')
        files.append((name,p.read_bytes()))
    if not {CONTROL,YAML}.issubset({n for n,_ in files}):raise ValueError('required files missing')
    out.mkdir(parents=True,exist_ok=False);records=[]
    for name,raw in files:
        adjusted=merged.encode() if name==CONTROL else old_yaml.encode() if name==YAML else raw
        dest=out/'src'/name;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(adjusted)
        records.append(dict(path='src/'+name,sha256=sha(adjusted),source_sha256=sha(raw),changed_for_pi_preservation=adjusted!=raw))
    manifest=dict(status='local_overlay_candidate',build_allowed=False,activate_allowed=False,packages=[DESC,BRINGUP],support_files=list(TOOLS),
        hardware_block_preserved_exactly=hardware(merged)[2]==old_block,initial_state_preserved=True,installed_control_sha256=control_sha,
        installed_yaml_sha256=yaml_sha,installed_yaml_path=yaml_path,files=records,
        untouched=['Pi repository/source/install','OpenCR correction','hardware source and ELF','Pi home scripts/poses','shell startup'],
        limitations=['no motor or controller activation','raw R6 position mismatch unresolved','physical calibration and capture profile missing'])
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2));return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('snapshot');p.add_argument('out');a=p.parse_args();root=Path(__file__).resolve().parents[2]
    files=subprocess.check_output(['git','ls-files','--',DESC,BRINGUP],cwd=root,text=True).splitlines()
    m=prepare(root,json.loads(Path(a.snapshot).read_text()),a.out,files);print(json.dumps(dict(files=len(m['files']),hardware_preserved=m['hardware_block_preserved_exactly'],build_allowed=False),indent=2))
