import hashlib,json,subprocess,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from build_r6_overlay_inactive import run,verify,PACKAGES
class BuildTests(unittest.TestCase):
    def fixture(self,root):
        for p in PACKAGES:(root/'src'/p).mkdir(parents=True)
        raw=b'unchanged';(root/'file').write_bytes(raw)
        (root/'manifest.json').write_text(json.dumps(dict(packages=list(PACKAGES),files=[dict(path='file',sha256=hashlib.sha256(raw).hexdigest())])))
        (root/'protected.json').write_text(json.dumps({str(root/'file'):hashlib.sha256(raw).hexdigest()}))
    def fake(self,timeout=False,orphan=False,kill=False):
        state={'time':0.,'members':[424243] if orphan or timeout else [],'signals':[],'waited':False}
        class Child:
            pid=424242;returncode=0 if orphan or not timeout else None
            def wait(self,timeout):
                if not state['waited'] and self.returncode is None:state['waited']=True;raise subprocess.TimeoutExpired('fake',timeout)
                return self.returncode
            def poll(self):return self.returncode
        child=Child()
        def signal(group,sig):
            self.assertEqual(group,424242);state['signals'].append(int(sig))
            if sig==9 or not kill:state['members']=[];child.returncode=child.returncode if child.returncode is not None else -int(sig)
        def sleep(dt):state['time']+=dt
        return state,child,signal,sleep
    def test_success_only_two_packages_and_bounded_internal_parallelism(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);self.fixture(root);seen={};st,ch,sig,sleep=self.fake()
            def popen(args,**kw):seen.update(args=args,**kw);return ch
            r=run(root,popen=popen,members=lambda pg:st['members'])
            self.assertEqual(r['status'],'complete');self.assertTrue(seen['start_new_session'])
            self.assertEqual(seen['env']['CMAKE_BUILD_PARALLEL_LEVEL'],'1');self.assertEqual(seen['env']['MAKEFLAGS'],'-j1')
            self.assertEqual(seen['args'][seen['args'].index('--packages-select')+1:seen['args'].index('--executor')],list(PACKAGES))
    def test_parent_exit_does_not_hide_orphan_and_kill_escalates(self):
        for timeout,orphan,kill in ((True,False,False),(False,True,False),(True,False,True)):
            with tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp);self.fixture(root);st,ch,sig,sleep=self.fake(timeout,orphan,kill)
                with patch('build_r6_overlay_inactive.os.killpg',side_effect=sig):
                    r=run(root,popen=lambda *a,**kw:ch,members=lambda pg:list(st['members']),clock=lambda:st['time'],sleep=sleep)
                self.assertEqual(r['status'],'failed');self.assertEqual(r['remaining_group'],[])
                self.assertEqual(st['signals'],[15,9] if kill else [15]);self.assertEqual(r['timed_out'],timeout)
                self.assertTrue((root/'build_result.json').is_file())
    def test_creation_failure_still_records_original_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);self.fixture(root)
            def fail(*a,**kw):raise OSError('spawn failed')
            r=run(root,popen=fail);self.assertEqual(r['status'],'failed');self.assertIn('spawn failed',r['original_error']);self.assertIsNone(r['pid'])
            self.assertTrue((root/'build_result.json').is_file())
    def test_corrupt_input_and_existing_install_fail_before_spawn(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);self.fixture(root);(root/'file').write_text('bad')
            with self.assertRaises(ValueError):verify(root)
            (root/'file').write_bytes(b'unchanged');(root/'install').mkdir()
            with self.assertRaises(FileExistsError):run(root,popen=lambda *a,**kw:self.fail('spawned'))
if __name__=='__main__':unittest.main()
