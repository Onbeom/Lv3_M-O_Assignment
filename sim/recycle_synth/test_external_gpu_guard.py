import copy
import os
import unittest
from external_gpu_guard import guard

class GuardTests(unittest.TestCase):
    def setUp(self):
        self.identity=dict(pid=12,start_ticks=1234,exe='/usr/share/rustdesk/rustdesk',exe_sha256='abc',uid=os.getuid())
        self.baseline=dict(self.identity,samples=[dict(gpu='7000,8151,3,0',compute='12, /usr/share/rustdesk/rustdesk, 140') for _ in range(5)])
        self.gpu=dict(free_mib=7000,total_mib=8151,compute_processes=['12, /usr/share/rustdesk/rustdesk, 140'])
    def test_verified_identity_only(self):
        r=guard(self.gpu,self.baseline,lambda pid:dict(self.identity))
        self.assertEqual(r['desktop_memory_mib'],140)
        with self.assertRaises(RuntimeError):guard(self.gpu)
        idle=copy.deepcopy(self.gpu);idle['compute_processes']=[]
        self.assertEqual(guard(idle)['mode'],'idle')
    def test_pid_reuse_binary_change_or_permission_block(self):
        for key,value in [('pid',13),('start_ticks',9999),('exe','/tmp/rustdesk'),('exe_sha256','changed')]:
            identity=dict(self.identity);identity[key]=value
            with self.subTest(key=key),self.assertRaises(RuntimeError):guard(self.gpu,self.baseline,lambda pid:identity)
        def fail(pid):raise PermissionError('denied')
        with self.assertRaises(RuntimeError):guard(self.gpu,self.baseline,fail)
    def test_other_process_memory_and_incomplete_data_block(self):
        cases=[dict(compute_processes=['99, python, 100']),dict(compute_processes=self.gpu['compute_processes']+['99,python,100']),
               dict(compute_processes=['12, /usr/share/rustdesk/rustdesk, N/A']),dict(compute_processes=['12, /usr/share/rustdesk/rustdesk, 257']),
               dict(free_mib=2047),dict(free_mib=float('nan')),dict(total_mib=0)]
        for changes in cases:
            g=dict(self.gpu);g.update(changes)
            with self.subTest(changes=changes),self.assertRaises(RuntimeError):guard(g,self.baseline,lambda pid:self.identity)
        b=copy.deepcopy(self.baseline);b['samples']=b['samples'][:4]
        with self.assertRaises(RuntimeError):guard(self.gpu,b,lambda pid:self.identity)

if __name__=='__main__':unittest.main()
