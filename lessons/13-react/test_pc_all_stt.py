"""STT 배치 옵션 시험. 네트워크·모델·GPU·ROS·마이크를 실행하지 않는다."""
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import pc_all


def args(**kw):
    result = dict(stt_device='cpu', stt_model='small', stt_compute_type='auto', bridge_arg=[],
                  mock=None, wake='로봇', listen='enrolled')
    result.update(kw)
    return SimpleNamespace(**result)


class SttOptions(unittest.TestCase):
    def test_default_cpu_and_explicit_cuda_commands(self):
        for device, compute in [('cpu', 'int8'), ('cuda', 'int8_float16')]:
            cmd, cwd = pc_all.bridge_cmd(args(stt_device=device))
            self.assertEqual(cmd[cmd.index('--stt-device')+1], device)
            self.assertEqual(cmd[cmd.index('--stt-model')+1], 'small')
            self.assertEqual(cmd[cmd.index('--stt-compute-type')+1], compute)
            self.assertEqual(cmd.count('--stt-device'), 1)

    def test_mock_receives_same_requested_placement(self):
        cmd, cwd = pc_all.bridge_cmd(args(stt_device='cuda', mock='scenario.json'))
        self.assertIn('scenario.json', cmd)
        self.assertEqual(cmd[cmd.index('--stt-device')+1], 'cuda')

    def test_cuda_mock_end_to_end_without_gpu(self):
        import json
        import subprocess
        import sys
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scenario = root/'scenario.json'
            scenario.write_text(json.dumps({'say_s': 0.01, 'events': [
                {'t': 0.1, 'msg': {'type': 'utterance', 'text': '로봇 프로그램 종료', 'needs_confirm': False}}]}))
            summary = root/'summary.json'
            result = subprocess.run([sys.executable, str(Path(pc_all.__file__)), '--mock', str(scenario),
                '--stt-device', 'cuda', '--log-dir', str(root), '--summary', str(summary)],
                capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            placement = json.loads(summary.read_text())['placement']
            self.assertEqual(placement['stt_requested']['stt_device'], 'cuda')
            self.assertEqual(placement['stt']['stt_device'], 'cuda')
            self.assertEqual(placement['stt']['stt_compute_type'], 'int8_float16')

    def test_explicit_compute_and_model(self):
        opts = pc_all.stt_options(args(stt_device='cuda', stt_model='large-v3-turbo', stt_compute_type='float16'))
        self.assertEqual(opts, dict(stt_device='cuda', stt_model='large-v3-turbo', stt_compute_type='float16'))

    def test_invalid_device_compute_pairs(self):
        for device, compute in [('cpu', 'float16'), ('cpu', 'int8_float16'), ('cuda', 'int8')]:
            with self.subTest(device=device, compute=compute), self.assertRaises(ValueError):
                pc_all.stt_options(args(stt_device=device, stt_compute_type=compute))
        with self.assertRaises(ValueError):
            pc_all.stt_options(args(stt_model=' '))

    def test_duplicate_and_abbreviated_legacy_flags_rejected(self):
        for flag in ['--stt-device', '--stt-device=cuda', '--stt-model=small', '--stt-compute-type', '--stt-d=cuda', '--stt']:
            with self.subTest(flag=flag), self.assertRaises(ValueError):
                pc_all.stt_options(args(bridge_arg=[flag]))
        cmd, _ = pc_all.bridge_cmd(args(bridge_arg=['--no-tts']))
        self.assertIn('--no-tts', cmd)

    def test_requested_and_observed_placement_separate(self):
        with tempfile.TemporaryDirectory() as directory:
            launcher = pc_all.Launcher(args(stt_device='cuda', log_dir=directory))
            try:
                launcher.on_msg({'type': 'ready', 'stt_device': 'cpu', 'stt_model': 'small'})
                placement = launcher.summary['placement']
                self.assertEqual(placement['stt_requested']['stt_device'], 'cuda')
                self.assertEqual(placement['stt']['stt_device'], 'cpu')
                self.assertIsNone(placement['stt']['stt_compute_type'])
            finally:
                launcher.log_f.close()

    def test_parser_defaults_overrides_and_early_validation(self):
        for options, expected in [([], 'cpu'), (['--stt-device', 'cuda'], 'cuda')]:
            def stop_at_launcher(parsed):
                self.assertEqual(pc_all.stt_options(parsed)['stt_device'], expected)
                raise RuntimeError('parsed')
            with patch('sys.argv', ['pc_all.py', *options]), patch.object(pc_all, 'Launcher', stop_at_launcher):
                with self.assertRaisesRegex(RuntimeError, 'parsed'):
                    pc_all.main()
        with patch('sys.argv', ['pc_all.py', '--stt-device', 'cpu', '--stt-compute-type', 'float16']), patch.object(pc_all, 'Launcher') as launcher:
            with self.assertRaises(SystemExit) as exc:
                pc_all.main()
            self.assertEqual(exc.exception.code, 2)
            launcher.assert_not_called()


if __name__ == '__main__':
    unittest.main()
