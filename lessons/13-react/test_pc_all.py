#!/usr/bin/env python3
"""pc_all.py 모의 시험(네트워크·마이크·GPU·ROS 없음). 실행: python3 -m unittest test_pc_all -v"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent


def utt(t, text, confirm=False, doubts=None):
    if doubts is None:
        doubts = ['low_logprob'] if confirm else []
    return {'t': t, 'msg': {'type': 'utterance', 'text': text, 'needs_confirm': confirm,
                            'doubts': doubts, 'avg_logprob': -0.8 if 'low_logprob' in doubts else -0.2}}


QUIT = '로봇 프로그램 종료'
STOP = {'type': 'stop', 'text': '멈춰', 'word': '멈춰'}


class PcAllMock(unittest.TestCase):
    def run_mock(self, events, extra=(), sigint_after=None, stderr_lines=0, timeout=40):
        d = Path(tempfile.mkdtemp(prefix='pc_all_test_'))
        sc = d / 'sc.json'
        sc.write_text(json.dumps({'events': events, 'stderr_lines': stderr_lines, 'say_s': 0.2}, ensure_ascii=False))
        summ = d / 'summary.json'
        cmd = [sys.executable, str(HERE / 'pc_all.py'), '--mock', str(sc), '--summary', str(summ),
               '--log-dir', str(d), *extra]
        p = subprocess.Popen(cmd, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if sigint_after:
            time.sleep(sigint_after)
            p.send_signal(signal.SIGINT)
        out, _ = p.communicate(timeout=timeout)
        self.last_out = out
        s = json.loads(summ.read_text())
        return p.returncode, s, out, d

    def assert_no_job_cmd_after(self, s, t_stop):
        late = [x for x in s.get('published', []) if x['t'] > t_stop
                and x['d'].get('action') == 'twist' and (x['d'].get('vx') or x['d'].get('wz'))]
        self.assertEqual(late, [], f'정지 뒤 움직임 명령이 나감: {late[:3]}')

    def test_1_chat_confirm_status_quit(self):
        ev = [utt(0.3, '안녕 반가워'),
              utt(1.0, '캔 집어서 수거함에 넣어', confirm=True),
              utt(1.6, '네'),
              utt(5.5, '지금 뭐 하고 있어?'),
              utt(6.2, '페트 집어 줘', confirm=True),
              utt(6.8, '아니'),
              utt(7.5, '로봇 프로그램 종료')]
        code, s, out, d = self.run_mock(ev, ['--mock-plan-s', '0.5', '--mock-step-s', '0.5'], stderr_lines=5000)
        self.assertEqual(code, 0, out)
        self.assertEqual(s['exit_reason'], 'voice_quit')
        st = s['placement']['stt']
        self.assertEqual((st['stt_device'], st['stt_model'], st['stt_compute_type'], st['follow_up'], st['listen']),
                         ('cpu', 'small', 'int8', '30', 'enrolled'))
        texts = [x['text'] for x in s['says']]
        self.assertTrue(any('안녕하세요' in t for t in texts), texts)          # 일반 대화(LLM 분기)
        self.assertEqual(sum(1 for e in s['events'] if e['kind'] == 'confirm_ask'), 2)
        self.assertEqual(len(s['jobs']), 1, s['jobs'])                           # '아니'로 두 번째는 안 함
        self.assertEqual(s['jobs'][0]['result'], 'done')
        self.assertTrue(any('쉬고 있어요' in t or '결과는' in t for t in texts), texts)   # 상태 답
        self.assertTrue(any('하지 않을게요' in t for t in texts))
        self.assertEqual(s['bridge_exit_code'], 0)
        self.assertGreater((d / next(p.name for p in d.iterdir() if p.name.endswith('stderr.log'))).stat().st_size,
                           5000 * 200)                                            # stderr 계속 소비(막힘 없음)

    def test_2_stop_while_planning(self):
        ev = [utt(0.3, '캔 집어 줘'), {'t': 1.0, 'msg': {'type': 'stop', 'text': '멈춰', 'word': '멈춰'}},
              utt(4.0, '로봇 프로그램 종료')]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '2.0', '--mock-step-s', '1.0'])
        self.assertEqual(code, 0, out)
        stop = next(x for x in s['stops'] if x['source'] == 'voice')
        self.assertLess(stop['handled_ms'], 50, stop)                           # LLM 계획을 기다리지 않음
        self.assertEqual(stop['job'], 1)
        self.assertEqual(s['jobs'][0]['result'], 'stopped')
        self.assert_no_job_cmd_after(s, stop['t'])
        stops_sent = [x for x in s['published'] if x['d'].get('action') == 'stop' and x['t'] >= stop['t']]
        self.assertTrue(any(x['pub'] == 'pick_task' for x in stops_sent), stops_sent)
        self.assertTrue(any(x['pub'] == 'base' for x in stops_sent), stops_sent)

    def test_3_stop_while_executing_blocks_late_commands(self):
        ev = [utt(0.3, '캔 집어 줘'), {'t': 1.2, 'msg': {'type': 'stop', 'text': '정지', 'word': '정지'}},
              utt(4.0, '로봇 프로그램 종료')]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '2.0'])
        self.assertEqual(code, 0, out)
        stop = next(x for x in s['stops'] if x['source'] == 'voice')
        self.assertLess(stop['handled_ms'], 50, stop)
        self.assertGreater(len(s['blocked']), 0, '모의 실행기가 stop을 무시하고 보낸 명령이 차단돼야 함')
        self.assert_no_job_cmd_after(s, stop['t'])
        fast = [x for x in s['published'] if x['d'].get('action') == 'twist' and abs(x['d'].get('vx') or 0) > 0.08 + 1e-9]
        self.assertEqual(fast, [], '전진 속도 상한 0.08 m/s를 넘는 twist')
        self.assertGreater(s['clamped'], 0)
        self.assertIn(s['jobs'][0]['result'], ('stopped', 'replan_limit', 'all_steps_done', 'done'))

    def test_4_new_instruction_preempts(self):
        ev = [utt(0.3, '캔 집어 줘'), utt(1.2, '페트 집어 줘'), utt(5.0, '로봇 프로그램 종료')]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '1.5'])
        self.assertEqual(code, 0, out)
        self.assertEqual(len(s['jobs']), 2)
        self.assertEqual(s['jobs'][1]['result'], 'done')
        job1_after = [b for b in s['blocked'] if b['job'] == 1]
        self.assertGreater(len(job1_after), 0)                                   # 1번 작업의 늦은 명령 차단

    def test_5_bridge_fatal(self):
        ev = [utt(0.3, '캔 집어 줘'), {'t': 0.8, 'msg': {'type': 'error', 'text': '녹음 멈춤', 'fatal': True}}]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '2.0'])
        self.assertEqual(code, 2, out)
        self.assertEqual(s['exit_reason'], 'bridge_fatal')
        self.assertTrue(any(x['source'] == 'shutdown' for x in s['stops']))
        self.assert_no_job_cmd_after(s, next(x for x in s['stops'] if x['source'] == 'shutdown')['t'])

    def test_6_bridge_crash_eof(self):
        ev = [utt(0.3, '캔 집어 줘'), {'t': 0.8, 'exit': 3}]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '2.0'])
        self.assertEqual(code, 2, out)
        self.assertEqual(s['exit_reason'], 'bridge_exit')
        self.assertEqual(s['bridge_exit_code'], 3)
        self.assert_no_job_cmd_after(s, next(x for x in s['stops'] if x['source'] == 'shutdown')['t'])

    def test_7_ctrl_c(self):
        ev = [utt(0.3, '캔 집어 줘'), utt(30, '로봇 프로그램 종료')]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '3.0'], sigint_after=1.5)
        self.assertEqual(code, 130, out)
        self.assertEqual(s['exit_reason'], 'ctrl_c')
        with self.assertRaises(ProcessLookupError):                              # 우리가 띄운 브리지는 끝남
            os.kill(s['bridge_pid'], 0)
        self.assert_no_job_cmd_after(s, next(x for x in s['stops'] if x['source'] == 'shutdown')['t'])

    # ---- 검토(ToClaude.md) 회귀 시험 ----
    def test_8_stop_or_shutdown_during_route_creates_no_job(self):
        ev = [utt(0.3, '저기 정리 부탁해'), {'t': 0.8, 'msg': STOP}, utt(3.0, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--mock-route-s', '1.0'])
        self.assertEqual(code, 0, out)
        self.assertEqual(s['jobs'], [], s['jobs'])
        self.assertTrue(any('분기 중' in d['why'] for d in s['dropped']), s['dropped'])
        self.assert_no_job_cmd_after(s, 0)
        ev = [utt(0.3, '저기 정리 부탁해'), {'t': 0.8, 'msg': {'type': 'error', 'text': '녹음 멈춤', 'fatal': True}}]
        code, s, out, _ = self.run_mock(ev, ['--mock-route-s', '1.5'])
        self.assertEqual(code, 2, out)
        self.assertEqual(s['jobs'], [], s['jobs'])
        self.assert_no_job_cmd_after(s, 0)

    def test_9_slow_old_utterance_does_not_override_new(self):
        ev = [utt(0.3, '저기 정리 부탁해'), utt(0.5, '캔 집어 줘'), utt(4.0, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--mock-route-s', '1.0', '--mock-plan-s', '0.2', '--mock-step-s', '0.3'])
        self.assertEqual(code, 0, out)
        self.assertEqual([j['goal'] for j in s['jobs']], ['캔 집어 줘'])
        self.assertTrue(any(d['text'] == '저기 정리 부탁해' for d in s['dropped']), s['dropped'])

    def test_10_confirm_needs_full_clear_answer(self):
        ev = [utt(0.3, '캔 집어 줘', confirm=True),
              utt(1.0, '네가 뭘 할 수 있어?'),                     # 앞부분만 '네' → 실행 안 함(대화)
              utt(1.6, '페트 집어 줘', confirm=True),
              utt(2.3, '네', confirm=True, doubts=['low_logprob']),  # 저확신 '네' → 다시 물음
              utt(3.0, '네'), utt(3.1, '네'),                        # 중복 '네' → 작업 하나
              utt(6.0, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '0.3'])
        self.assertEqual(code, 0, out)
        self.assertEqual([j['goal'] for j in s['jobs']], ['페트 집어 줘'], s['jobs'])
        asks = [e for e in s['events'] if e['kind'] == 'confirm_ask']
        self.assertEqual([(e['text'], e['again']) for e in asks],
                         [('캔 집어 줘', False), ('페트 집어 줘', False), ('페트 집어 줘', True)])

    def test_11_confirm_short_speech_ok_stop_and_expiry(self):
        ev = [utt(0.3, '캔 집어 줘', confirm=True), utt(1.0, '네', confirm=True, doubts=['short_speech']),
              utt(3.5, '페트 집어 줘', confirm=True), {'t': 4.2, 'msg': STOP}, utt(4.8, '네'), utt(6.0, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '0.3'])
        self.assertEqual(code, 0, out)
        self.assertEqual([j['goal'] for j in s['jobs']], ['캔 집어 줘'], s['jobs'])   # 정지 뒤 '네'는 실행 안 함
        self.assertTrue(any(x['had_pending'] for x in s['stops'] if x['source'] == 'voice'))
        ev = [utt(0.3, '캔 집어 줘', confirm=True), utt(2.0, '네'), utt(3.0, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--confirm-timeout', '0.5'])
        self.assertEqual(code, 0, out)
        self.assertEqual(s['jobs'], [], '만료된 확인에 대한 네는 실행하면 안 됨')

    def test_12_questions_with_object_nouns_are_chat(self):
        ev = [utt(0.3, '페트병이 뭐야?'), utt(0.8, '캔은 어디에 버리는 게 좋아?'), utt(1.3, '팔 아파'),
              utt(1.8, '캔 집어 줄 수 있어?'), utt(2.3, '앞으로 가지 마'), utt(2.8, '앞으로 가 줘'), utt(5.5, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.2', '--mock-step-s', '0.3'])
        self.assertEqual(code, 0, out)
        self.assertEqual([j['goal'] for j in s['jobs']], ['앞으로 가 줘'], s['jobs'])

    def test_13_new_instruction_aborts_pi_skill_first(self):
        ev = [utt(0.3, '캔 집어 줘'), utt(1.5, '페트 집어 줘'), utt(7.5, QUIT)]
        code, s, out, _ = self.run_mock(ev, ['--mock-plan-s', '0.1', '--mock-step-s', '0.2', '--mock-pi-s', '3.0'])
        self.assertEqual(code, 0, out)
        st = s['pi_states']
        self.assertFalse(any(x['state'] == 'busy' for x in st), st)              # 새 요청이 busy로 버려지지 않음
        ab = next(x for x in st if x['worker'] == 1 and x['state'] == 'aborted')
        late = [x for x in s['published'] if x['pub'] == 'pi_arm' and x['d']['worker'] == 1 and x['t'] > ab['t']]
        self.assertEqual(late, [], '취소된 Pi worker가 계속 움직임')
        self.assertTrue(s['jobs'][1]['waited_pi'])
        self.assertEqual(s['jobs'][1]['result'], 'done')
        pk = [x for x in s['published'] if x['pub'] == 'pick_task']
        acts = [x['d']['action'] for x in pk]
        i_stop = acts.index('stop')
        self.assertEqual(acts[:i_stop + 1].count('move'), 1)                     # move(1) → stop → move(2) 순서
        self.assertIn('move', acts[i_stop + 1:])


if __name__ == '__main__':
    unittest.main(verbosity=2)
