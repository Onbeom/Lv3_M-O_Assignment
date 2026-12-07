"""Offline URDF collision-geometry floor and AABB audit; never certifies a motion."""
import hashlib
import itertools
import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from nominal_urdf_fk import Tree,origin

def stl_vertices(path):
    data=Path(path).read_bytes()
    if len(data)>=84 and len(data)==84+50*struct.unpack_from('<I',data,80)[0]:
        n=struct.unpack_from('<I',data,80)[0]
        if not n:raise ValueError('empty STL')
        dtype=np.dtype([('normal','<f4',3),('vertices','<f4',(3,3)),('attr','<u2')])
        v=np.frombuffer(data,dtype=dtype,count=n,offset=84)['vertices'].reshape(-1,3).astype(float)
    else:
        rows=[line.split()[1:] for line in data.decode('ascii').splitlines() if line.strip().startswith('vertex ')]
        v=np.array(rows,float)
    if v.ndim!=2 or v.shape[1]!=3 or not len(v) or not np.isfinite(v).all():raise ValueError('invalid STL vertices')
    return v

def corners(lower,upper):return np.array(list(itertools.product(*zip(lower,upper))),float)

def audit(urdf,repo,q,grip=.01,include_vertices=False):
    tree=Tree(urdf);positions=dict(zip(('joint1','joint2','joint3','joint4'),q))
    positions.update(gripper_left_joint=grip,gripper_right_joint=grip,wheel_left_joint=0.,wheel_right_joint=0.)
    records=[];sources={};missing=[]
    for link in ET.parse(urdf).getroot().findall('link'):
      name=link.attrib['name']
      for index,c in enumerate(link.findall('collision')):
        g=c.find('geometry');mesh=g.find('mesh');box=g.find('box');cyl=g.find('cylinder')
        if mesh is not None:
            uri=mesh.attrib['filename'];prefix='package://turtlebot3_manipulation_description/'
            if not uri.startswith(prefix):raise ValueError('unknown geometry URI')
            file=Path(repo)/'turtlebot3_manipulation_description'/uri[len(prefix):]
            if not file.is_file():missing.append(str(file));continue
            v=stl_vertices(file)*np.array([float(x) for x in mesh.get('scale','1 1 1').split()])
            sources[str(file)]=hashlib.sha256(file.read_bytes()).hexdigest();kind='mesh_vertices'
        elif box is not None:
            half=np.array([float(x) for x in box.attrib['size'].split()])/2;v=corners(-half,half);kind='box_exact'
        elif cyl is not None:
            # Circumscribing local box: conservative transformed bounds, not exact cylinder contact.
            half=np.array([float(cyl.attrib['radius'])]*2+[float(cyl.attrib['length'])/2]);v=corners(-half,half);kind='cylinder_enclosing_box'
        else:raise ValueError('unsupported geometry')
        try:t=tree.transform(name,positions,root='base_footprint')@origin(c.find('origin'))
        except ValueError as e:missing.append(name+': '+str(e));continue
        v=(t[:3,:3]@v.T).T+t[:3,3]
        row=dict(link=name,index=index,kind=kind,lower=v.min(axis=0).tolist(),upper=v.max(axis=0).tolist())
        if include_vertices:row['vertices']=np.unique(v,axis=0).tolist()
        records.append(row)
    # Parent/child contacts and connected housings need a reviewed collision matrix.
    # Every overlap is retained, including intentional contacts: no automatic exemption.
    overlaps=[]
    for a,b in itertools.combinations(records,2):
        if a['link']==b['link']:continue
        if np.all(np.array(a['lower'])<=b['upper']) and np.all(np.array(b['lower'])<=a['upper']):
            overlaps.append([a['link'],a['index'],b['link'],b['index']])
    moving=[x for x in records if x['link'] in ('link2','link3','link4','link5','wrist_bracket','camera_link','gripper_left_link','gripper_right_link')]
    return dict(logical=q,geometry=records,mesh_sha256=sources,missing=missing,moving_geometry_min_z=min((x['lower'][2] for x in moving),default=None),aabb_overlap_pairs=overlaps,execution_allowed=False,collision_free_certified=False,limitations=['AABB overlaps are unresolved, not confirmed mesh collisions','No permitted-contact matrix, narrow-phase or swept-path check','Support and cables absent from URDF; camera TF and calibration unverified','Assumed gripper value and nominal zero wheel spin; results do not represent current robot pose'])
