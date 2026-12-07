"""Read-only numerical FK of an already expanded URDF; no ROS/robot dependencies."""
import math
import xml.etree.ElementTree as ET
import numpy as np


def xyz(value):
    a=np.array([float(x) for x in value.split()])
    if a.shape!=(3,) or not np.isfinite(a).all():raise ValueError('finite xyz required')
    return a


def rotation(axis,angle):
    axis=np.asarray(axis,float)
    if axis.shape!=(3,) or not np.isfinite(axis).all() or not math.isfinite(angle) or not math.isclose(np.linalg.norm(axis),1.,abs_tol=1e-8):raise ValueError('unit axis/finite angle required')
    x,y,z=axis;k=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(angle)*k+(1-math.cos(angle))*(k@k)


def origin(element):
    t=np.eye(4)
    if element is not None:
        t[:3,3]=xyz(element.get('xyz','0 0 0'));roll,pitch,yaw=xyz(element.get('rpy','0 0 0'))
        t[:3,:3]=rotation([0,0,1],yaw)@rotation([0,1,0],pitch)@rotation([1,0,0],roll)
    return t

class Tree:
    def __init__(self,path):
        root=ET.parse(path).getroot();self.parents={};self.links={x.attrib['name'] for x in root.findall('link')};self.joints={}
        for joint in root.findall('joint'):
            name=joint.attrib['name'];child=joint.find('child').attrib['link'];parent=joint.find('parent').attrib['link']
            if child in self.parents or name in self.joints:raise ValueError('non-tree/duplicate joint')
            self.parents[child]=(parent,joint);self.joints[name]=joint
        self.roots=self.links-self.parents.keys()
        if len(self.roots)!=1:raise ValueError('one root required')
    def transform(self,target,positions,root=None):
        root=root or next(iter(self.roots))
        if target not in self.links or root not in self.links:raise ValueError('unknown link')
        chain=[];seen=set();current=target
        while current!=root:
            if current in seen or current not in self.parents:raise ValueError('cycle or nonancestor root')
            seen.add(current);parent,joint=self.parents[current];chain.append(joint);current=parent
        t=np.eye(4)
        for joint in reversed(chain):
            t=t@origin(joint.find('origin'));kind=joint.attrib['type'];motion=np.eye(4)
            if kind!='fixed':
                name=joint.attrib['name']
                if name not in positions:raise ValueError('joint position explicitly required: '+name)
                value=float(positions[name]);axis=xyz(joint.find('axis').get('xyz','1 0 0'))
                if not math.isfinite(value):raise ValueError('nonfinite joint position')
                if kind in ('revolute','continuous'):motion[:3,:3]=rotation(axis,value)
                elif kind=='prismatic':motion[:3,3]=axis*value
                else:raise ValueError('unsupported joint type')
                t=t@motion
        return t


def floor_intersection(t,pixel,k):
    t=np.asarray(t,float);k=np.asarray(k,float);ray=t[:3,:3]@np.linalg.solve(k,[*pixel,1.])
    if ray[2]>=-1e-9 or t[2,3]<=0:return None
    point=t[:3,3]-t[2,3]/ray[2]*ray
    return point.tolist()
