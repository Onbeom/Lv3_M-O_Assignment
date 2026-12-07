import hashlib,json,sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from r6_pose_operator import load_reviewed_sdk,verify_overlay

class ProvenanceGuardTests(unittest.TestCase):
    def sdk_fixture(self,root):
        files={}
        for name in ('__init__.py','port_handler.py','packet_handler.py','protocol2_packet_handler.py'):
            path=root/name;path.write_text('# fixture '+name);files[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        record=root/'sdk.json';record.write_text(json.dumps(files));calls=[]
        class Port:pass
        class Packet:pass
        Port.__module__='dynamixel_sdk.port_handler';Packet.__module__='dynamixel_sdk.protocol2_packet_handler'
        def factory(version):calls.append(version);return Packet()
        factory.__module__='dynamixel_sdk.packet_handler'
        sdk=NS(__file__=str(root/'__init__.py'),PortHandler=Port,PacketHandler=factory)
        mods={'dynamixel_sdk.port_handler':NS(__file__=str(root/'port_handler.py')),'dynamixel_sdk.packet_handler':NS(__file__=str(root/'packet_handler.py')),'dynamixel_sdk.protocol2_packet_handler':NS(__file__=str(root/'protocol2_packet_handler.py'))}
        return record,sdk,mods,calls
    def test_actual_sdk_origin_and_each_used_module_must_match(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);record,sdk,mods,calls=self.sdk_fixture(root)
            with patch('r6_pose_operator.importlib.util.find_spec',return_value=NS(origin=str(root/'__init__.py'))),patch('r6_pose_operator.importlib.import_module',return_value=sdk),patch.dict(sys.modules,mods):
                self.assertEqual(len(load_reviewed_sdk(record)[1]),4);self.assertEqual(calls,[2.])
                calls.clear();mods['dynamixel_sdk.port_handler'].__file__=str(root/'wrong.py')
                with self.assertRaises(ValueError):load_reviewed_sdk(record)
                self.assertEqual(calls,[])
    def test_foreign_sdk_prefix_is_rejected_before_import(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);record,_,_,_=self.sdk_fixture(root)
            with patch('r6_pose_operator.importlib.util.find_spec',return_value=NS(origin='/tmp/other/dynamixel_sdk/__init__.py')),patch('r6_pose_operator.importlib.import_module') as load:
                with self.assertRaises(ValueError):load_reviewed_sdk(record)
                load.assert_not_called()
    def test_overlay_hardware_hash_and_actual_ament_paths(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);asset=root/'asset';asset.write_text('approved');library=root/'libhardware.so';library.write_text('approved ELF')
            packages={n:str(root/'install'/n/'share'/n) for n in ('turtlebot3_manipulation_description','turtlebot3_manipulation_bringup','turtlebot3_manipulation_hardware')}
            record=root/'record.json';record.write_text(json.dumps(dict(root=str(root),installed_files={str(asset):hashlib.sha256(asset.read_bytes()).hexdigest()},protected_hardware={str(library):hashlib.sha256(library.read_bytes()).hexdigest()},package_paths=packages)))
            env,audit=verify_overlay(record,root,env={},resolver=lambda e,p:packages)
            self.assertEqual(audit['protected_hardware'],1);self.assertTrue(env['LD_LIBRARY_PATH'].startswith(str(root)))
            with self.assertRaises(ValueError):verify_overlay(record,root,env={},resolver=lambda e,p:{**packages,'turtlebot3_manipulation_hardware':'/foreign'})
            library.write_text('changed')
            with self.assertRaises(ValueError):verify_overlay(record,root,env={},resolver=lambda e,p:self.fail('must not resolve after bad hash'))
if __name__=='__main__':unittest.main()
