"""Pure fresh R6 status and command-specific arrival checks; no hardware imports."""
import math
from arm_frames import PROFILE,raw_safe
from arm_r6_safety import vector,scalar,within

def validate_arm(snapshot,now):
    if not isinstance(snapshot,tuple) or len(snapshot)!=2:raise ValueError('missing R6 status')
    d,received=snapshot
    if not isinstance(d,dict) or not 0<=scalar(now)-scalar(received)<=.5:raise ValueError('R6 status stale')
    if d.get('limits_profile')!=PROFILE or d.get('limits_frame')!='logical_urdf' or d.get('joint_state_frame')!='raw_motor' or d.get('motion_ready') is not True or d.get('auto_home') is not False or d.get('fault'):raise ValueError('R6 profile/command rejected or not ready')
    vector(d.get('offsets'),4)
    if not raw_safe(d.get('joints'),d.get('offsets')):raise ValueError('R6 current raw joints outside limits')
    if not 0<=scalar(d.get('joint_age_s'))<=.5:raise ValueError('joint measurement stale')
    if not 0<=scalar(d.get('grip_age_s'))<=.5:raise ValueError('gripper measurement stale')
    scalar(d.get('gripper'))
    if type(d.get('status_seq')) is not int or d['status_seq']<0:raise ValueError('missing arm status generation')
    return d

def arrived(d,task_id,minimum_status_seq,grip=False):
    if not isinstance(task_id,str) or d.get('arm_task_id')!=task_id or d.get('command_accepted') is not True:return False
    if type(d.get('status_seq')) is not int or d['status_seq']<=minimum_status_seq:return False
    # Age of the measurement must postdate command acceptance in the arm node's own clock.
    if d.get('measurement_after_command') is not True:return False
    if grip:
        goal=scalar(d.get('gripper_target'));return abs(scalar(d.get('gripper'))-goal)<=.001
    q=vector(d.get('joints'),4);goal=vector(d.get('raw_target'),4)
    return max(abs(a-b) for a,b in zip(q,goal))<=.01 and d.get('busy') is False
