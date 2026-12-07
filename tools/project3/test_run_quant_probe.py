import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import MagicMock
from run_quant_probe import supervise

class SupervisorTests(unittest.TestCase):
    def simulate(self,results,returncode):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);child=MagicMock();child.pid=987654;child.wait.side_effect=results;child.poll.return_value=returncode
            spawn=MagicMock(return_value=child)
            record=supervise(['fixed-child'],{'PYTHONPATH':'isolated'},root,root/'log',root/'result',spawn)
            saved=json.loads((root/'result').read_text());self.assertEqual(saved,record)
            self.assertEqual(record['pid'],child.pid);self.assertTrue(record['child_exited']);spawn.assert_called_once()
            self.assertEqual(spawn.call_args.args[0],['fixed-child'])
            return record,child
    def test_normal_exit(self):
        r,p=self.simulate([0],0);self.assertEqual(r['status'],'complete');p.terminate.assert_not_called();p.kill.assert_not_called()
    def test_abnormal_exit(self):
        r,p=self.simulate([7],7);self.assertEqual(r['exit_code'],7);self.assertEqual(r['status'],'error');p.kill.assert_not_called()
    def test_timeout_terminate(self):
        r,p=self.simulate([subprocess.TimeoutExpired('fixed-child',120),-15],-15)
        self.assertTrue(r['timed_out']);self.assertEqual(r['exit_code'],-15);p.terminate.assert_called_once();p.kill.assert_not_called()
    def test_terminate_ignored_kills_only_spawned_handle(self):
        r,p=self.simulate([subprocess.TimeoutExpired('fixed-child',120),subprocess.TimeoutExpired('fixed-child',5),-9],-9)
        self.assertEqual(r['status'],'error');self.assertTrue(r['timed_out']);p.terminate.assert_called_once();p.kill.assert_called_once()
        self.assertEqual([c.kwargs['timeout'] for c in p.wait.call_args_list],[120,5,5])

if __name__=='__main__':unittest.main()
