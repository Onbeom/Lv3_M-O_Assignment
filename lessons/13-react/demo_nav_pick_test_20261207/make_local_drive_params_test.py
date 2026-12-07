#!/usr/bin/env python3
"""NEW TEST scoped Nav2 config. Reads original draft unchanged; no robot commands or approval creation."""
import argparse,copy,json,math,re
from pathlib import Path
import yaml
HERE=Path(__file__).resolve().parent


def make(scope,radius,map_yaml):
    if not re.fullmatch('demo_live_[a-f0-9]{8}',scope) or not .30<=radius<=1.:raise ValueError('bounded scoped full-envelope radius required')
    src=HERE.parent/'nav_cfg/compare_dwb_rpp/rpp_draft.yaml'
    original=yaml.safe_load(src.read_text());out={};ns='/'+scope
    rp=radius/math.cos(math.pi/16)
    footprint=json.dumps([[round(rp*math.cos(i*math.pi/8),6),round(rp*math.sin(i*math.pi/8),6)] for i in range(16)])
    for name in ('map_server','planner_server','controller_server','bt_navigator','behavior_server','velocity_smoother'):
        out[ns+'/'+name]=copy.deepcopy(original[name])
    for name in ('local_costmap','global_costmap'):
        out[ns+'/'+name+'/'+name]=copy.deepcopy(original[name][name])
    for item in out.values():item['ros__parameters']['use_sim_time']=False
    mp=out[ns+'/map_server']['ros__parameters'];mp.update(frame_id='odom',yaml_filename=str(Path(map_yaml).resolve()),topic_name='map')
    for name in ('local_costmap','global_costmap'):
        c=out[ns+'/'+name+'/'+name]['ros__parameters'];c.update(global_frame='odom',robot_base_frame='base_footprint',footprint=footprint,footprint_padding=.03,
             transform_tolerance=.3,update_frequency=5.,publish_frequency=5.)
        c['obstacle_layer']['scan']['topic']='/scan';c['obstacle_layer']['scan']['inf_is_valid']=False
        c['obstacle_layer']['scan']['raytrace_min_range']=.23
        c['inflation_layer']['inflation_radius']=max(.45,radius+.10)
        if 'static_layer' in c:c['static_layer']['map_topic']=ns+'/map'
    c=out[ns+'/controller_server']['ros__parameters'];shim=c['FollowPath'];shim['rotate_to_heading_angular_vel']=.15
    r=shim['primary_controller'];r.update(max_linear_vel=.04,max_angular_vel=.15,regulated_linear_scaling_min_speed=.02,rotate_to_heading_angular_vel=.15,min_approach_linear_velocity=.015)
    out[ns+'/planner_server']['ros__parameters']['GridBased'].update(tolerance=.05,allow_unknown=False)
    b=out[ns+'/bt_navigator']['ros__parameters'];b.update(global_frame='odom',odom_topic='/odom',transform_tolerance=.3,default_nav_to_pose_bt_xml=str(HERE/'single_goal_no_recovery_test.xml'))
    v=out[ns+'/velocity_smoother']['ros__parameters'];v.update(max_velocity=[.04,0.,.15],min_velocity=[0.,0.,-.15],odom_topic='/odom',velocity_timeout=.2)
    b=out[ns+'/behavior_server']['ros__parameters'];b.update(global_frame='odom',local_frame='odom',behavior_plugins=['wait'],max_rotational_vel=.15)
    return out


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scope',required=True);p.add_argument('--radius',type=float,required=True);p.add_argument('--map',required=True);p.add_argument('--out',required=True)
    a=p.parse_args()
    with Path(a.out).open('x') as f:yaml.safe_dump(make(a.scope,a.radius,a.map),f,sort_keys=False)
if __name__=='__main__':main()
