"""Tests for llm_light_bench (no server, no model call)."""
import json, os, socket, subprocess, sys, tempfile, time, unittest
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import llm_light_bench as B


class T(unittest.TestCase):
    def test_prompt_matches_pc_all_source(self):
        import ast
        src = (HERE / 'pc_all.py').read_text(); tree = ast.parse(src)
        route = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'route')
        expr = next(n.value for n in ast.walk(route) if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'prompt')
        code = compile(ast.Expression(expr), 'pc_all', 'eval')
        for text, hist in (('캔을 수거해', ''), ('안녕', '사용자: 하이 / 로봇: 안녕하세요')):
            self.assertEqual(eval(code, {}, dict(text=text, hist=hist)), B.router_prompt(text, hist))
        sch = next(n for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'ROUTER_SCHEMA')
        self.assertEqual(ast.literal_eval(sch.value), B.ROUTER_SCHEMA)

    def test_body_options_and_think(self):
        q = B.body_for('qwen2.5:1.5b', 2048, 'p'); g = B.body_for('gemma4:e4b', 4096, 'p')
        self.assertNotIn('think', q); self.assertIs(g['think'], False)
        self.assertEqual(q['options'], dict(temperature=0.0, seed=42, num_predict=128, num_ctx=2048))
        self.assertEqual(g['format'], B.ROUTER_SCHEMA); self.assertFalse(q['stream'])

    def test_fixtures(self):
        self.assertEqual(len(B.load_cases()), 24)
        L = B.long_fixture(); self.assertEqual([v['id'] for v in L], ['long_a_robot', 'long_b_chat'])
        self.assertGreater(len(L[1]['hist']), 3000)

    def test_build_model_dir_links_only_and_refuses_missing(self):
        with tempfile.TemporaryDirectory() as t:
            src = Path(t) / 'src'; (src / 'blobs').mkdir(parents=True); m = src / 'manifests' / B.REG / 'm' / 'x'; m.parent.mkdir(parents=True)
            (src / 'blobs' / 'sha256-aa').write_bytes(b'w'); (src / 'blobs' / 'sha256-cc').write_bytes(b'c')
            m.write_text(json.dumps(dict(layers=[dict(digest='sha256:aa', size=1)], config=dict(digest='sha256:cc', size=1))))
            out = B.build_model_dir(Path(t) / 'dst', {'m:x': {}}, src)
            self.assertEqual(out['m:x']['disk_bytes'], 2)
            self.assertTrue((Path(t) / 'dst/blobs/sha256-aa').is_symlink())
            with self.assertRaises(SystemExit): B.build_model_dir(Path(t) / 'dst2', {'m:y': {}}, src)
            m.write_text(json.dumps(dict(layers=[dict(digest='sha256:bb', size=1)], config=dict(digest='sha256:cc', size=1))))
            with self.assertRaises(SystemExit): B.build_model_dir(Path(t) / 'dst3', {'m:x': {}}, src)

    def test_port_free(self):
        s = socket.socket(); s.bind(('127.0.0.1', 0)); s.listen(); p = s.getsockname()[1]
        try: self.assertFalse(B.port_free(p))
        finally: s.close()

    def test_stop_group_only_own(self):
        other = subprocess.Popen(['sleep', '30'], start_new_session=True)
        mine = subprocess.Popen(['bash', '-c', 'sleep 30 & sleep 30'], start_new_session=True)
        try:
            time.sleep(.3); pg = os.getpgid(mine.pid); self.assertGreaterEqual(len(B.group_pids(pg)), 2)
            self.assertEqual(B.stop_group(pg, wait=3), []); self.assertIsNone(other.poll())     # other group untouched
        finally:
            other.kill(); other.wait(); mine.wait()

    def test_shared_port_refused_and_dry_run_starts_nothing(self):
        r = subprocess.run([sys.executable, str(HERE / 'llm_light_bench.py'), '--port', '11434'], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)
        r = subprocess.run([sys.executable, str(HERE / 'llm_light_bench.py'), '--port', '11599'], capture_output=True, text=True, timeout=120)
        d = json.loads(r.stdout); self.assertIn('would_start', d); self.assertEqual(d['configs'][0], 'qwen2.5:1.5b@4096')

    def test_preflight_blocks_on_gpu_failure(self):
        orig = B.gpu_state; B.gpu_state = lambda: (False, dict(error='NVML mismatch'))
        try: why, g = B.preflight(11598); self.assertTrue(any('GPU' in w for w in why)); self.assertIsNone(g)
        finally: B.gpu_state = orig


if __name__ == '__main__':
    unittest.main()
