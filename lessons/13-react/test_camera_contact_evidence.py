import unittest
from types import SimpleNamespace
import xml.etree.ElementTree as ET
from camera_contact_evidence import classify

def edge(name,kind):return ET.Element('joint',name=name,type=kind)

class ContactEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.tree=SimpleNamespace(parents={'arm':('base',edge('hinge','revolute')),'bracket':('arm',edge('mount','fixed')),'camera':('bracket',edge('cam','fixed'))})
    def test_fixed_chain_identified_but_not_allowed(self):
        r=classify(self.tree,{},[['arm',0],['camera',0]])
        self.assertEqual(r['category'],'fixed_assembly_overlap');self.assertFalse(r['automatically_allowed'])
    def test_old_srdf_wrong_adjacency_not_imported(self):
        r=classify(self.tree,{frozenset(['base','camera']):'Adjacent'},[['base',0],['camera',0]])
        self.assertEqual(r['category'],'unexplained_overlap')
    def test_actual_adjacent_still_requires_review(self):
        r=classify(self.tree,{frozenset(['base','arm']):'Adjacent'},[['base',0],['arm',0]])
        self.assertEqual(r['category'],'original_adjacent_contact_needs_review');self.assertFalse(r['automatically_allowed'])

if __name__=='__main__':unittest.main()
