#!/usr/bin/env python3
"""Patch only a NEW inactive artifact copy: RSP geometric states and raw command bounds."""
import argparse,ast,hashlib,json,shutil
from pathlib import Path

PROFILE='r6-logical-v2'
VALIDATE='''
def frame_setup(mode,r6,frame,raw_offsets,rsp_topic):
    if not r6:return [0.]*4,'/joint_states'
    if mode=='hardware':
        if frame!='r6-logical-v2' or rsp_topic!='/joint_states_urdf':raise ValueError('hardware R6 frame contract missing')
        if any(v=='UNSET' for v in raw_offsets):raise ValueError('explicit saved hardware offsets required')
    elif frame!='nominal':raise ValueError('explicit nominal frame required for mock/Isaac')
    offsets=[float(v) if v!='UNSET' else 0. for v in raw_offsets]
    if len(offsets)!=4 or not all(math.isfinite(v) for v in offsets):raise ValueError('four finite offsets required')
    if mode!='hardware' and any(v!=0 for v in offsets):raise ValueError('nominal mock offsets must be explicit zero')
    limits=[(-.9*math.pi,.9*math.pi),(-.57*math.pi,1.12),(-.3*math.pi,.25),(-1.30,.35)]
    if any(max(lo+o,-math.pi)>=min(hi+o,math.pi) for (lo,hi),o in zip(limits,offsets)):raise ValueError('empty raw command intersection')
    return offsets,rsp_topic if mode=='hardware' else '/joint_states'

'''

def once(s,a,b):
    if s.count(a)!=1:raise ValueError('expected one patch anchor: '+a[:50])
    return s.replace(a,b,1)

def prepare(source,out):
    source=Path(source);out=Path(out)
    if out.exists():raise FileExistsError(out)
    m=json.loads((source/'manifest.json').read_text())
    for row in m['files']:
        p=source/row['path']
        if p.is_symlink() or hashlib.sha256(p.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('source SHA mismatch')
    out.mkdir();shutil.copytree(source/'src',out/'src');shutil.copyfile(source/'protected.json',out/'protected.json')
    bring=out/'src/turtlebot3_manipulation_bringup/launch/robot.launch.py';s=bring.read_text()
    s=once(s,'from pathlib import Path','from pathlib import Path\nimport math')
    s=once(s,'def start(context):',VALIDATE+'def start(context):')
    s=once(s,"    simulated = mode == 'isaac'", "    simulated = mode == 'isaac'\n    offsets,rsp_topic=frame_setup(mode,arg('project3_cameras').lower()=='true',arg('capture_frame_profile'),[arg('arm_offset_j'+str(i)) for i in range(1,5)],arg('rsp_joint_states_topic'))")
    s=once(s,"        'project3_cameras': arg('project3_cameras'),", "        'project3_cameras': arg('project3_cameras'),\n        **{'arm_offset_j'+str(i+1):str(value) for i,value in enumerate(offsets)},")
    s=once(s,"        Node(package='robot_state_publisher', executable='robot_state_publisher',", "        Node(package='robot_state_publisher', executable='robot_state_publisher',\n             remappings=[('/joint_states',rsp_topic)],")
    declarations="        DeclareLaunchArgument('capture_frame_profile',default_value='UNSET'),\n        DeclareLaunchArgument('rsp_joint_states_topic',default_value='UNSET'),\n"+''.join("        DeclareLaunchArgument('arm_offset_j%d',default_value='UNSET'),\n"%i for i in range(1,5))
    s=once(s,"        DeclareLaunchArgument('mode',",declarations+"        DeclareLaunchArgument('mode',");ast.parse(s);bring.write_text(s)
    urdf=out/'src/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro';s=urdf.read_text()
    declarations=''.join('  <xacro:arg name="arm_offset_j%d" default="UNSET"/>\n'%i for i in range(1,5))
    s=once(s,'  <xacro:arg name="project3_cameras"',declarations+'  <xacro:arg name="project3_cameras"')
    args=''.join('    motor_offset_j%d="${float(\'$(arg arm_offset_j%d)\') if floor_pick else 0.0}"\n'%(i,i) for i in range(1,5))
    s=once(s,'    name="TurtleBot3ManipulationSystem"',args+'    name="TurtleBot3ManipulationSystem"');urdf.write_text(s)
    control=out/'src/turtlebot3_manipulation_description/ros2_control/turtlebot3_manipulation_system.ros2_control.xacro';s=control.read_text()
    # Macro parameters propagate the saved encoder zero into command interfaces only.
    s=once(s,'params="name prefix floor_pick:=false', 'params="name prefix motor_offset_j1:=0 motor_offset_j2:=0 motor_offset_j3:=0 motor_offset_j4:=0 floor_pick:=false')
    s=s.replace('<xacro:arm_interfaces prefix="${prefix}"', '<xacro:arm_interfaces '+ ' '.join('motor_offset_j%d="${motor_offset_j%d}"'%(i,i) for i in range(1,5))+' prefix="${prefix}"')
    s=once(s,'name="arm_interfaces" params="prefix', 'name="arm_interfaces" params="prefix motor_offset_j1:=0 motor_offset_j2:=0 motor_offset_j3:=0 motor_offset_j4:=0')
    # Edit each command_interface in the arm macro; the URDF joint limits stay untouched.
    import re
    for i in range(1,5):
        pattern=r'(<joint name="\$\{prefix\}joint%d">\s*<command_interface name="position">\s*<param name="min">)\$\{(.*?)\}(</param>\s*<param name="max">)\$\{(.*?)\}(</param>)'%i
        def patch(match):
            return match[1]+'${max(-pi,('+match[2]+')+motor_offset_j'+str(i)+')}' +match[3]+'${min(pi,('+match[4]+')+motor_offset_j'+str(i)+')}' +match[5]
        s,n=re.subn(pattern,patch,s,flags=re.S)
        if n!=1:raise ValueError('one arm command interface required')
    control.write_text(s)
    for row in m['files']:
        p=out/row['path'];old=row['sha256'];row['sha256']=hashlib.sha256(p.read_bytes()).hexdigest()
        if row['sha256']!=old:row['frame_patch_from_sha256']=old
    m.update(status='calibrated_frame_overlay_candidate',frame_profile=PROFILE,build_allowed=False,activate_allowed=False,
             note='Raw command envelope is conservative conversion range, not verified physical motor limits.')
    (out/'manifest.json').write_text(json.dumps(m,indent=2));return m

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source');p.add_argument('out');a=p.parse_args();m=prepare(a.source,a.out);print(json.dumps(dict(files=len(m['files']),profile=PROFILE)))
