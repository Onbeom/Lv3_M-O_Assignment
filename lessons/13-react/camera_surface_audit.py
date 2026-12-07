"""Export nominal geometry to a standalone FCL CPU process; no ROS or hardware."""
import hashlib
import json
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from camera_mesh_audit import stl_vertices
from nominal_urdf_fk import Tree,origin

def export_geometry(urdf,repo,q,grip=.01):
    tree=Tree(urdf);positions=dict(zip(('joint1','joint2','joint3','joint4'),q))
    positions.update(gripper_left_joint=grip,gripper_right_joint=grip,wheel_left_joint=0.,wheel_right_joint=0.)
    blocks=[];source_hashes={}
    for link in ET.parse(urdf).getroot().findall('link'):
      name=link.attrib['name']
      if name=='pi_camera_link':continue
      for index,c in enumerate(link.findall('collision')):
        t=tree.transform(name,positions,root='base_footprint')@origin(c.find('origin'));g=c.find('geometry')
        mesh=g.find('mesh');box=g.find('box');cylinder=g.find('cylinder')
        if mesh is not None:
            uri=mesh.attrib['filename'];prefix='package://turtlebot3_manipulation_description/'
            if not uri.startswith(prefix):raise ValueError('unsupported mesh URI')
            file=Path(repo)/'turtlebot3_manipulation_description'/uri[len(prefix):]
            v=stl_vertices(file)*np.array([float(x) for x in mesh.get('scale','1 1 1').split()])
            if len(v)%3:raise ValueError('mesh triangles incomplete')
            v=v@t[:3,:3].T+t[:3,3];text=' '.join(format(float(x),'.17g') for x in v.reshape(-1))
            blocks.append(f'{name} {index} M {len(v)//3}\n{text}\n');source_hashes[str(file)]=hashlib.sha256(file.read_bytes()).hexdigest()
        elif box is not None or cylinder is not None:
            head=f"{name} {index} B {box.attrib['size']}" if box is not None else f"{name} {index} C {cylinder.attrib['radius']} {cylinder.attrib['length']}"
            blocks.append(head+'\n'+' '.join(format(float(x),'.17g') for x in t[:3,:].reshape(-1))+'\n')
        else:raise ValueError('unsupported geometry')
    return str(len(blocks))+'\n'+''.join(blocks),source_hashes

def probe(urdf,repo,q,binary,grip=.01):
    data,hashes=export_geometry(urdf,repo,q,grip);start=time.monotonic()
    with tempfile.TemporaryDirectory(prefix='p3-fcl-') as tmp:
        path=Path(tmp)/'geometry.txt';path.write_text(data)
        r=subprocess.run([str(Path(binary).resolve()),str(path)],text=True,capture_output=True,timeout=30.,check=True)
    result=json.loads(r.stdout)
    return dict(status='nominal_fcl_surface_contacts_only',execution_allowed=False,physical_pose_certified=False,logical=q,assumed_gripper_m=grip,elapsed_s=time.monotonic()-start,geometry_input_sha256=hashlib.sha256(data.encode()).hexdigest(),binary_sha256=hashlib.sha256(Path(binary).read_bytes()).hexdigest(),urdf_sha256=hashlib.sha256(Path(urdf).read_bytes()).hexdigest(),mesh_sha256=hashes,probe=result,limitations=['FCL reported mesh contacts are numerical surface tests; absent contacts do not resolve full containment or certify all solid interiors','Contact count capped at4096 per pair; positions/depth are not permitted-contact certificates','No allowed-contact matrix, continuous path, support or cable model','Actual transforms and current robot start pose unverified; no device APIs used'])
