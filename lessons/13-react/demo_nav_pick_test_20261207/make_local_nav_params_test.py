#!/usr/bin/env python3
"""Create TEST planner config from an explicit full-robot envelope; no defaults claim certification."""
import argparse,json,re
from pathlib import Path
import yaml


def parameters(namespace,footprint):
    import math
    if not re.fullmatch(r'demo_preview_[a-f0-9]{8}',namespace):raise ValueError('scoped test namespace required')
    if not isinstance(footprint,list) or len(footprint)<4:raise ValueError('full-robot polygon evidence required')
    for p in footprint:
        if (not isinstance(p,list) or len(p)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) or abs(x)>1.5 for x in p)):
            raise ValueError('bounded finite footprint points required')
    # Footprint is a submitted geometric CLAIM. Runtime publication remains absent, not enabled by this config.
    key='/'+namespace
    return {key+'/map_server':{'ros__parameters':{'frame_id':'odom','topic_name':'map'}},
      key+'/planner_server':{'ros__parameters':{'expected_planner_frequency':1.,'planner_plugins':['GridBased'],
        'GridBased':{'plugin':'nav2_navfn_planner::NavfnPlanner','tolerance':.05,'use_astar':True,'allow_unknown':False}}},
      key+'/global_costmap/global_costmap':{'ros__parameters':{
        'global_frame':'odom','robot_base_frame':'base_footprint','update_frequency':2.,'publish_frequency':1.,
        'transform_tolerance':.3,'resolution':.05,'track_unknown_space':True,'footprint':json.dumps(footprint),
        'footprint_padding':.03,'plugins':['static_layer','obstacle_layer','inflation_layer'],
        'static_layer':{'plugin':'nav2_costmap_2d::StaticLayer','map_topic':key+'/map','map_subscribe_transient_local':True},
        'obstacle_layer':{'plugin':'nav2_costmap_2d::ObstacleLayer','observation_sources':'scan',
          'scan':{'topic':'/scan','data_type':'LaserScan','clearing':True,'marking':True,'inf_is_valid':False,
                  'obstacle_max_range':3.0,'obstacle_min_range':.23,'raytrace_max_range':3.4,'raytrace_min_range':.23}},
        'inflation_layer':{'plugin':'nav2_costmap_2d::InflationLayer','inflation_radius':.8,'cost_scaling_factor':5.}}}}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--namespace',required=True);p.add_argument('--envelope',required=True);p.add_argument('--out',required=True)
    a=p.parse_args();env=json.loads(Path(a.envelope).read_text());data=parameters(a.namespace,env['footprint'])
    with Path(a.out).open('x') as f:yaml.safe_dump(data,f,sort_keys=False)
    print('PLANNER ONLY; full robot envelope/low obstacles/source remain subject to separate actual review')
if __name__=='__main__':main()
