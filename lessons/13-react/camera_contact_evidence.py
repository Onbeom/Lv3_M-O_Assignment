"""Explain unresolved pairs; proposals never suppress collision checks."""
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path
from nominal_urdf_fk import Tree

def connecting_path(tree,a,b):
    graph={}
    for child,(parent,joint) in tree.parents.items():
        edge=dict(name=joint.attrib['name'],type=joint.attrib['type'])
        graph.setdefault(child,[]).append((parent,edge));graph.setdefault(parent,[]).append((child,edge))
    todo=[(a,[])];seen=set()
    while todo:
        node,path=todo.pop()
        if node==b:return path
        if node in seen:continue
        seen.add(node);todo.extend((n,path+[edge]) for n,edge in graph.get(node,[]) if n not in seen)
    raise ValueError('links not connected')

def classify(tree,entries,pair):
    a,b=pair[0][0],pair[1][0];path=connecting_path(tree,a,b)
    reason=entries.get(frozenset([a,b]))
    fixed=bool(path) and all(j['type']=='fixed' for j in path)
    adjacent=bool(path) and len(path)==1 and reason=='Adjacent'
    return dict(pair=pair,kinematic_path=path,original_srdf_reason=reason,category='fixed_assembly_overlap' if fixed else 'original_adjacent_contact_needs_review' if adjacent else 'unexplained_overlap',automatically_allowed=False,physical_clearance_certified=False)

def evidence(urdf,srdf,pairs):
    tree=Tree(urdf);entries={frozenset([e.attrib['link1'],e.attrib['link2']]):e.attrib.get('reason') for e in ET.parse(srdf).getroot().findall('disable_collisions')}
    return dict(execution_allowed=False,source_urdf_sha256=hashlib.sha256(Path(urdf).read_bytes()).hexdigest(),source_srdf_sha256=hashlib.sha256(Path(srdf).read_bytes()).hexdigest(),pairs=[classify(tree,entries,p) for p in pairs],limitations=['Original SRDF was generated for earlier camera arrangement; only exact actual kinematic paths are evidence','Fixed assembly overlaps do not change with joint motion, but assembly fit is not physically certified','Actuated Adjacent pairs remain unresolved; no blanket neighbor exclusion or Never-rule import'])
