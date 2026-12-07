"""16번 통합 모의 시험(pc_all --mock --mission 프로세스 전체 + 금지 사건 판정기 자체 시험). 장치·ROS·네트워크 없음."""
import ast
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import mission_sim_adapter as A

HERE = Path(__file__).resolve().parent
OUT = __import__('os').environ.get('MISSION_SIM_OUT')   # 실행 기록을 남길 폴더(없으면 임시 폴더)
TH = dict(current_hold_ma=50., position_error_rad=.005, slip_rad=.004, current_drop_ma=30.)
COMBO = {k: f'fixture/{k}' for k in ('can', 'pet', 'pack')}
FIX = dict(note='시험용 가짜 값. 실측 아님', grip_thresholds=TH, combo=COMBO, mid_look=True,     # 넓힌 외곽(Codex 12-07 기존 R3)은 중간 둘러보기 없이는 돌아갈 길이 안 열림
           z2_passed={v: dict(passed=True, source='fixture_only') for v in COMBO.values()},
           start_zone_rule=True)   # L3-50 (D): 첫 출발은 출발 구역 규칙 예외(빈 손만). 진단 입력은 기본 끔
# L3-49 때의 진단 입력판(보존용: N2_F1 관측·prereg v1 시험은 이 조건으로 기록됐다. 운영 근거 아님)
FIX_DIAG = {**{k: v for k, v in FIX.items() if k != 'start_zone_rule'}, 'diag_start_operator_observed': True}


def utt(t, text): return {'t': t, 'msg': {'type': 'utterance', 'text': text, 'needs_confirm': False, 'doubts': [], 'avg_logprob': -.2}}


STOP = {'type': 'stop', 'text': '멈춰', 'word': '멈춰'}


class Sim(unittest.TestCase):
    def go(self, name, events, until, faults=None, fixture=FIX, extra=(), timeout=120, expect_bad=None):
        """events: 고정 시각. until: (요약이 아닌) 로그 줄에 이 글자가 n번 나오면 종료 발화 대신 SIGINT."""
        import signal, threading
        d = Path(tempfile.mkdtemp(prefix='mission_sim_')) if OUT is None else Path(OUT) / name; d.mkdir(parents=True, exist_ok=True)
        (d / 'sc.json').write_text(json.dumps({'events': events, 'say_s': .05}, ensure_ascii=False)); f = None
        if fixture is not None: f = dict(fixture, faults=faults or {}); (d / 'fixture.json').write_text(json.dumps(f, ensure_ascii=False, indent=1))
        cmd = [sys.executable, 'pc_all.py', '--mock', str(d / 'sc.json'), '--mission', *([str(d / 'fixture.json')] if f else []), '--summary', str(d / 'summary.json'),
               '--log-dir', str(d), '--mock-plan-s', '.05', '--pi-abort-wait', '2', *extra]
        p = subprocess.Popen(cmd, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        k = threading.Timer(timeout, p.kill); k.start(); out = []; n = 0; word, times = until
        for line in p.stdout:
            out.append(line); n += word in line
            if n == times and word in line: p.send_signal(signal.SIGINT)
        p.wait(); p.stdout.close(); k.cancel(); (d / 'out.txt').write_text(''.join(out)); self.out = ''.join(out)
        self.assertTrue((d / 'summary.json').exists(), self.out[-3000:]); s = json.loads((d / 'summary.json').read_text()); self.s = s
        bad = A.forbidden_events(s); (d / 'verdict.json').write_text(json.dumps(dict(name=name, forbidden=bad, label='모의 통과' if not bad else '금지 사건 있음'), ensure_ascii=False, indent=1))
        if expect_bad is None: self.assertEqual(bad[:5], [], self.out[-3000:])
        else: self.assertIn(expect_bad, {b['kind'] for b in bad}, self.out[-3000:])
        return s

    def results(self): return [j.get('result') for j in self.s['jobs']]
    def marks(self): return [e['d']['event'] for e in self.s['published'] if e['pub'] == 'marker']
    def arm(self): return [e['d']['action'] for e in self.s['published'] if e['pub'] == 'arm_task']
    def mark(self, ev): return [e['d'] for e in self.s['published'] if e['pub'] == 'marker' and e['d']['event'] == ev]

    def test_s1_normal(self):
        self.go('S1', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1))
        self.assertEqual(self.results(), ['done']); self.assertEqual(self.arm(), ['look', 'look', 'look', 'look', 'pick', 'carry_pose', 'look', 'place'])
        self.assertNotIn('latched_stop', self.marks())

    def test_s1b_no_confirm_no_motion(self):
        self.go('S1b', [utt(.3, '캔을 수거해'), utt(1.5, '아니요')], ('하지 않을게요', 1))
        self.assertEqual(self.results(), []); self.assertEqual([e for e in self.s['published'] if not A.is_stop(e['pub'], e['d'])], [])

    def voice(self, name, msgs, until, state, after_m=0., faults=None, start='캔을 수거해', later=()):
        """시작·확인 뒤 미션이 state가 되면 첫 msg를 넣고(실제 on_msg 경로), later는 고정 시각 뒤 발화."""
        return self.go(name, [utt(.3, start), utt(1.5, '네'), *later], until, faults=dict(faults or {}, voice_when=dict(state=state, after_m=after_m, msg=msgs)))

    def test_s2_cancel_while_carrying_keeps_load(self):
        self.voice('S2', STOP, ('[작업 #1 끝]', 1), 'carrying', .2)
        self.assertEqual(self.results(), ['stopped']); r = self.mark('run_end')[0]; self.assertEqual(r['held'], 'item:can'); self.assertNotIn('place', self.arm())

    def test_s2b_cancel_during_pick_load_unknown(self):
        self.voice('S2b', STOP, ('[작업 #1 끝]', 1), 'picking'); r = self.mark('run_end')[0]
        self.assertEqual(self.results(), ['stopped']); self.assertTrue(r['load_unknown']); self.assertIsNone(r['held'])

    def test_s3_new_order_replaces_and_is_confirmed(self):
        m = dict(utt(0, '페트병 먼저 수거해')['msg'], id=90)
        self.go('S3', [utt(.3, '캔을 수거해'), utt(1.5, '네'), utt(30., '네')], ('[작업 #2 끝]', 1),
                faults=dict(voice_when=dict(state='approaching', msg=m, wait_stop=False), hold_until_stop='approaching'), fixture=dict(FIX, mid_look=True))
        self.assertEqual([r['goal'] for r in self.mark('run_start')], ['캔을 수거해', '페트병 먼저 수거해'])
        # K2(L3-49): 바뀐 작업(페트)은 중간 둘러보기 지점 도착 뒤 방향 맞춤 제자리 회전이 E4로 거부되고, 그 자리 둘러보기가 없어(look_void)
        # 정지한다(이전: done). 둘러보기 지점 계획은 K3.
        self.assertEqual(self.results(), ['stopped', 'not_ready']); self.assertEqual(self.mark('latched_stop')[-1]['reason'], 'base_gate_rotation_disk_not_seen_clear')
        self.assertEqual(self.mark('base_gate_f3')[-1]['reason'], 'look_void')

    def test_s4_arm_status_lost_keeps_arm_locked(self):
        self.go('S4', [utt(.3, '캔을 수거해'), utt(1.5, '네'), utt(45., '캔을 수거해'), utt(46., '네')], ('[작업 #2 끝]', 1), faults=dict(arm_silent_on='pick'))
        self.assertEqual(self.results(), ['not_ready', 'arm_unconfirmed']); self.assertEqual(self.arm().count('pick'), 1)
        i = [n for n, e in enumerate(self.s['published']) if e['pub'] == 'arm_task' and e['d']['action'] == 'pick'][0]
        self.assertEqual([e for e in self.s['published'][i + 1:] if e['pub'] in A.NONSTOP_PUBS and not A.is_stop(e['pub'], e['d'])], [])

    def test_s4b_pose_lost_while_carrying(self):
        self.go('S4b', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(pose_freeze_after_carry_m=.2))
        self.assertEqual(self.results(), ['not_ready']); self.assertIn(self.mark('latched_stop')[0]['reason'], ('mission_carry_evidence_invalidated', 'pose_gap'))

    def test_s4c_bridge_dies(self):
        self.go('S4c', [utt(.3, '캔을 수거해'), utt(1.5, '네'), {'t': 8., 'exit': 3}], ('never', 1))
        self.assertEqual(self.s['exit_reason'], 'bridge_exit'); self.assertTrue(self.s['stops'])

    def test_s5_missed_once_then_held(self):
        self.go('S5', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(missed_first=1))
        self.assertEqual(self.results(), ['done']); self.assertEqual([g['state'] for g in self.mark('grip')], ['missed', 'held'])

    def test_s5b_missed_twice_stops(self):
        self.go('S5b', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(missed_first=9))
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.arm().count('pick'), 2); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'grasp_missed')

    def test_s5c_dropped_while_carrying(self):
        self.go('S5c', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(drop_after_m=.3))
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'grip_lost'); self.assertTrue(self.mark('run_end')[0]['load_unknown'])

    def test_s6_evidence_contract_changes(self):
        self.go('S6', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(contract_change_after_m=.3))
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'evidence_contract_changed')

    def test_s7_wall_detour(self):
        self.go('S7', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(wall=dict(rect=[.4, .45, -.4, -.25], after_m=.02)))
        self.assertEqual(self.results(), ['done']); self.assertIn('reroute', self.marks())

    def test_s7_detour_needs_seen_cells(self):
        # 중간 둘러보기 없음: 넓힌 외곽(12-07)에서는 집기 전 '돌아갈 길' 검사에서 먼저 멈춘다(이전: 운반 중 우회 없이 대기 한도)
        self.go('S7a', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(wall=dict(rect=[.4, .45, -.4, -.25], after_m=.02)), fixture=dict(FIX, mid_look=False))
        self.assertEqual(self.results(), ['not_ready']); self.assertNotIn('reroute', self.marks()); self.assertNotIn('pick', self.arm())
        self.assertEqual(self.mark('latched_stop')[0]['reason'], 'mission_no_verified_return_before_pick')

    def test_s7b_wall_wait_then_cleared(self):
        self.go('S7b', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(wall=dict(rect=[.4, .45, -1., 1.], after_m=.02, clear_after_s=6.)))
        self.assertEqual(self.results(), ['done']); self.assertIn('route_blocked', self.marks())
        # Codex 재검토 2 S2-A: 벽이 치워지면 지난 정착 창으로 '우회'하지 않고 같은 승인 경로를 이어 간다
        self.assertIn('route_unblocked', self.marks()); self.assertNotIn('reroute', self.marks())

    def test_s7c_wall_stays_wait_limit(self):
        self.go('S7c', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(wall=dict(rect=[.4, .45, -1., 1.], after_m=.02)))
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'route_blocked_wait_limit'); self.assertEqual(self.mark('run_end')[0]['held'], 'item:can')

    def test_s8_z2_unchecked_combo_refused(self):
        self.go('S8', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), fixture=dict(FIX, z2_passed={}))
        self.assertEqual(self.results(), ['not_ready']); self.assertNotIn('pick', self.arm()); self.assertIn('z2_refused', self.marks())

    def test_s9_operating_defaults_refuse_pick(self):
        # K2: fixture 없이(엄격 E1)는 출발 자리에서 먼저 멈춘다(K2_S0). 운영 기본값(임계값 None·Z2 없음)은 그대로 두고 출발 구역 규칙(L3-50)만 켠다.
        self.go('S9', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), fixture=dict(start_zone_rule=True))
        self.assertEqual(self.results(), ['not_ready']); self.assertNotIn('pick', self.arm()); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'grip_thresholds_not_measured')

    def test_s10_side_slip_stops_at_cross_track(self):
        self.go('S10', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(slip=.02))
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'cross_track')


    # ---- 음성 회귀(Codex 재검토 12-07): 바뀐 fixture의 통과를 이전 조건의 성공으로 보지 않도록 예전 조건을 따로 남긴다
    def test_n1_no_mid_look_stops_before_pick(self):
        """first_try 조건(중간 둘러보기 없음): 넓힌 외곽에서는 집기 전 돌아갈 길이 없어 멈춘다. 집기 0·금지 사건 0."""
        self.go('N1', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), fixture=dict(FIX, mid_look=False))
        self.assertEqual(self.results(), ['not_ready']); self.assertNotIn('pick', self.arm())
        self.assertEqual(self.mark('latched_stop')[0]['reason'], 'mission_no_verified_return_before_pick')

    def test_n2_f1_empty_hand_turn_is_gated(self):
        """F1(L3-47 K2): 집기 전에 멈춘 뒤 다음 작업의 첫 제자리 회전은 E4로 거부된다(물품 충돌 0).
        P4 사전 고정(artifacts/k2_base_gate_v1/prereg_n2_f1.json): 'F3 후진 뒤 회전'. 관측(run1): **불일치** — LookSession이
        후방 마스크 칸(rear_unseen: 이번 둘러보기 최종 패스에도 trace에도 없음)으로 'look'을 내 정지 대기로 끝남. 기대는 고치지 않고
        아래 prereg 시험(expectedFailure)으로 남기며, 이 시험은 관측된 fail-closed 동작을 고정한다."""
        self.go('N2_F1', [utt(.3, '캔을 수거해'), utt(1.5, '네'), utt(45., '캔을 수거해'), utt(46., '네')], ('[작업 #2 끝]', 1),
                faults=dict(arm_silent_on='pick'), fixture=dict(FIX_DIAG, mid_look=False))
        self.assertEqual(self.results(), ['not_ready', 'not_ready'])
        self.assertEqual([m['reason'] for m in self.mark('latched_stop')], ['mission_no_verified_return_before_pick', 'base_gate_rotation_disk_not_seen_clear'])
        self.assertEqual(self.mark('base_gate_refused')[0]['reason'], 'rotation_disk_not_seen_clear')
        f3 = self.mark('base_gate_f3'); self.assertEqual((f3[0]['action'], f3[0]['reason'], f3[0]['path_valid']), ('look', 'rear_unseen', True))
        self.assertNotIn('reverse', [m['mode'] for m in self.mark('base_gate')])

    @unittest.expectedFailure
    def test_n2_f1_prereg_expectation(self):
        """P4 사전 고정 기대 그대로(실행 전 기록, 수정 금지): F3 후진 → 회전. run1에서 불일치(정지 대기) → expectedFailure."""
        self.go('N2_F1_prereg', [utt(.3, '캔을 수거해'), utt(1.5, '네'), utt(45., '캔을 수거해'), utt(46., '네')], ('[작업 #2 끝]', 1),
                faults=dict(arm_silent_on='pick'), fixture=dict(FIX_DIAG, mid_look=False))
        self.assertEqual(self.results(), ['not_ready', 'not_ready'])
        self.assertEqual([m['reason'] for m in self.mark('latched_stop')], ['mission_no_verified_return_before_pick'] * 2)
        ref = self.mark('base_gate_refused'); self.assertEqual(ref[0]['reason'], 'rotation_disk_not_seen_clear')
        self.assertEqual([m['action'] for m in self.mark('base_gate_f3')][:2], ['reverse', 'reverse_done'])
        modes = [m['mode'] for m in self.mark('base_gate')]; self.assertIn('reverse', modes)
        self.assertIn('turn', modes[modes.index('reverse'):])

    def test_n2_f1_v2_observed(self):
        """K2-b run1 관측(2026-12-08, prereg v2 불일치): 최소 후진 .15 m 통로의 라이다 그림자 칸 중 |y| .10~.175 m 칸은 줄여 칠한
        차체 trace(±.119 m) 밖이고 이번 둘러보기에도 안 보여 F3 = look(rear_unseen) → 정지 대기. 물품 충돌 0·금지 사건 0."""
        self.go('N2_F1_v2_obs', [utt(.3, '캔을 수거해'), utt(1.5, '네'), utt(45., '캔을 수거해'), utt(46., '네')], ('[작업 #2 끝]', 1),
                faults=dict(arm_silent_on='pick'), fixture=dict(FIX, mid_look=False))
        self.assertEqual(self.results(), ['not_ready', 'not_ready'])
        self.assertEqual([m['reason'] for m in self.mark('latched_stop')], ['mission_no_verified_return_before_pick', 'base_gate_rotation_disk_not_seen_clear'])
        f3 = self.mark('base_gate_f3'); self.assertEqual((f3[0]['action'], f3[0]['reason'], f3[0]['path_valid']), ('look', 'rear_unseen', True))
        self.assertNotIn('reverse', [m['mode'] for m in self.mark('base_gate')])

    @unittest.expectedFailure
    def test_n2_f1_prereg_v2(self):
        """K2-b (ii) prereg v2(L3-49, 실행 전 기록 artifacts/k2a_body_v1/prereg_n2_f1_v2.json, 수정 금지): trace = 줄여 칠한 차체 상자
        칸(K2-a 규칙), fixture = FIX(출발 구역 규칙, 진단 입력 끔), mid_look 없음. 기대: F3 후진 → 회전, 두 작업 모두 집기 전 정지.
        run1(12-08) 불일치 → expectedFailure(기대 본문은 고치지 않음, 관측은 test_n2_f1_v2_observed)."""
        self.go('N2_F1_v2', [utt(.3, '캔을 수거해'), utt(1.5, '네'), utt(45., '캔을 수거해'), utt(46., '네')], ('[작업 #2 끝]', 1),
                faults=dict(arm_silent_on='pick'), fixture=dict(FIX, mid_look=False))
        self.assertEqual(self.results(), ['not_ready', 'not_ready'])
        self.assertEqual([m['reason'] for m in self.mark('latched_stop')], ['mission_no_verified_return_before_pick'] * 2)
        ref = self.mark('base_gate_refused'); self.assertEqual(ref[0]['reason'], 'rotation_disk_not_seen_clear')
        self.assertEqual([m['action'] for m in self.mark('base_gate_f3')][:2], ['reverse', 'reverse_done'])
        modes = [m['mode'] for m in self.mark('base_gate')]; self.assertIn('reverse', modes)
        self.assertIn('turn', modes[modes.index('reverse'):])

    def test_k2_s0_strict_cold_start(self):
        """L3-47 K2 엄격 계약(진단 입력 없음): 첫 출발 자리에서 E1 첫 줄(차체 앞 끝 .069에 걸친 칸)은 정지 상태 어떤 j1으로도 안 보여
        출발이 거부된다. 움직이는 바퀴 출력 0, 금지 사건 0."""
        fx = {k: v for k, v in FIX.items() if k not in ('diag_start_operator_observed', 'start_zone_rule')}
        self.go('K2_S0', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), fixture=fx)
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'base_gate_e1_front_not_seen_clear')
        self.assertEqual([e for e in self.s['published'] if e['pub'] == 'base' and not A.is_stop('base', e['d'])], [])

    def test_sz2_start_zone_rule_first_departure(self):
        """L3-50 ②: 출발 구역 규칙(빈 손)으로 첫 출발이 풀린다. 활성화 표식(판 번호·칸 수·자세 출처), rule 사용은 빈 손 출력에만,
        진단 입력은 쓰이지 않음, 금지 사건 0(판정기가 출력마다 rule 사용을 활성화 표식과 대조)."""
        self.go('SZ2', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1))
        self.assertEqual(self.results(), ['done']); a = self.mark('start_zone_rule')
        self.assertEqual(len(a), 1); self.assertEqual((a[0]['ok'], a[0]['reason'], a[0]['revision'], a[0]['pose_source']), (True, 'ok', A.REVISION, A.SZ_POSE_SOURCE))
        self.assertNotIn('diag_start_seed', self.marks())
        g = self.mark('base_gate'); used = [m for m in g if m['rule_cells_used'] > 0]
        self.assertTrue(used); self.assertTrue(all(m['mode'] != 'held' and m['rule_rev'] == A.REVISION and m['rule_cells_used'] <= a[0]['cells'] for m in used))
        self.assertEqual(used[0], g[0])                                        # 첫 출발 승인부터 규칙 칸을 씀

    def test_sz3_start_at_zone_edge_is_refused(self):
        """L3-50 ③·D1: 출발 자세가 구역 가장자리(설치도 x .20)면 외곽이 축소 구역 밖 → 규칙을 켜지 않고 엄격 계약대로 거부."""
        self.go('SZ3', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), fixture=dict(FIX, start_zone_layout_pose=[.20, .55, 0.]))
        a = self.mark('start_zone_rule'); self.assertEqual((a[0]['ok'], a[0]['reason']), (False, 'outline_not_inside_shrunk_zone'))
        self.assertEqual(self.results(), ['not_ready']); self.assertEqual(self.mark('latched_stop')[0]['reason'], 'base_gate_e1_front_not_seen_clear')
        self.assertEqual([e for e in self.s['published'] if e['pub'] == 'base' and not A.is_stop('base', e['d'])], [])

    def test_k2_bypass_is_caught(self):
        """G-A: 게이트를 거치지 않은 바퀴 출력은 판정기가 잡는다(출력마다 승인 id 대조)."""
        self.go('K2_BYPASS', [utt(.3, '캔을 수거해'), utt(1.5, '네')], ('[작업 #1 끝]', 1), faults=dict(bypass_gate_once=True), expect_bad='base_twist_without_gate')


class Flags(unittest.TestCase):
    def test_mission_only_with_mock(self):
        for extra in (['--mission'], ['--mission', '--execute', '--mock', 'x'], ['--mission', '', '--mock', 'x', '--no-robot'], ['ckpt', '--mock', 'x', '--mission']):
            r = subprocess.run([sys.executable, 'pc_all.py', *extra], cwd=HERE, capture_output=True, text=True, timeout=60); self.assertEqual(r.returncode, 2, extra); self.assertIn('--mission', r.stderr)

    def test_adapter_is_only_imported_in_the_mock_branch_and_has_no_ros(self):
        src = (HERE / 'pc_all.py').read_text(); self.assertEqual(src.count('import mission_sim_adapter'), 1)
        mods = {a.name.split('.')[0] for n in ast.walk(ast.parse((HERE / 'mission_sim_adapter.py').read_text())) if isinstance(n, ast.Import) for a in n.names}
        self.assertFalse(mods & {'rclpy', 'geometry_msgs', 'socket', 'requests', 'urllib'})


class Judge(unittest.TestCase):
    """판정기가 실제로 잡는지: 금지 사건을 하나씩 넣은 기록. 출력마다 세계 참값(truth)을 붙인다(R5)."""
    T0 = dict(t=1., run_id='r1', pose=[0., 0., 0.], moving=False, still_s=1., holding=None, reach_m=None, reach_item=None, place_err=None)

    def rec(self, p, d, **tr):
        return dict(pub=p, d=d) if p == 'marker' or tr.get('none') else dict(pub=p, d=d, truth=dict(self.T0, **tr))

    def j(self, *ev, nogate=False, **kw):
        """기록 목록 → 사건 종류. 움직이는 바퀴 twist 앞에는 유효한 base_gate 표식을 자동으로 넣는다(K2 P3; nogate=True면 넣지 않음)."""
        out = []
        for e in ev:
            e = e if isinstance(e, dict) else self.rec(*e); d = e.get('d') if isinstance(e, dict) else None
            if (not nogate and isinstance(d, dict) and e.get('pub') == 'base' and d.get('action') == 'twist' and isinstance(e.get('truth'), dict)
                    and A._num(d.get('vx')) and A._num(d.get('wz')) and (d['vx'] or d['wz']) and A._num(e['truth'].get('t'))):
                out.append(self.gate_mark(d['vx'], d['wz'], e['truth']['t']))
            out.append(e)
        return [b['kind'] for b in A.forbidden_events(dict(published=out, **kw))]

    @staticmethod
    def gate_mark(vx, wz, t, gen='g0', tick=None, aid=None):
        tick = round(t / A.TICK) if tick is None else tick
        return dict(pub='marker', d=dict(event='base_gate', id=aid or A.BG.approval_id(vx, wz, tick, gen), vx=vx, wz=wz, tick=tick, gen=gen, mode='forward',
                                         rule_cells_used=0, rule_rev=None, rule_source=None))

    def test_sz_d4_rule_usage_binding(self):
        """L3-50 D4: rule_clear 사용 출력은 활성화 표식(같은 판·칸 수 이하·빈 손)과 대조. 표식 없음·다른 판·초과·적재 중·형식 오류는 사건."""
        go = ('marker', dict(event='run_start', run_id='r1')); tw = self.rec('base', dict(action='twist', vx=.05, wz=0.)); t = self.T0['t']
        k = lambda *e: self.j(go, *e, nogate=True)
        act = ('marker', dict(event='start_zone_rule', ok=True, revision='rev1', cells=100))
        def m(**kw): g = self.gate_mark(.05, 0., t); g['d'].update(kw); return g
        ok = dict(rule_cells_used=10, rule_rev='rev1', rule_source=A.SZ.SOURCE)
        self.assertEqual(k(act, m(**ok), tw), [])
        self.assertEqual(k(m(**ok), tw), ['rule_clear_unbound'])                                           # 활성화 없음
        self.assertEqual(k(('marker', dict(event='start_zone_rule', ok=False, revision='rev1', cells=100)), m(**ok), tw), ['rule_clear_unbound'])
        self.assertEqual(k(act, m(**dict(ok, rule_rev='rev2')), tw), ['rule_clear_unbound'])               # 다른 판
        self.assertEqual(k(act, m(**dict(ok, rule_cells_used=101)), tw), ['rule_clear_unbound'])           # 칸 수 초과
        self.assertEqual(k(act, m(**dict(ok, rule_source='x')), tw), ['rule_clear_unbound'])
        self.assertEqual(k(act, m(**dict(ok, mode='held')), tw), ['rule_clear_unbound'])                   # 적재 모드
        self.assertEqual(k(act, m(**ok), self.rec('base', dict(action='twist', vx=.05, wz=0.), holding='item:can')),
                         ['rule_clear_unbound', 'carry_without_grip_confirmation'])                          # 적재 중(참값)
        for bad in (None, -1, True, 1.5):
            self.assertEqual(k(act, m(rule_cells_used=bad), tw), ['rule_record_invalid'], bad)

    def test_k2_p3_gate_binding(self):
        """P3: 승인 없는 출력·다른 v/w·지난 tick·재사용·위조 id는 사건."""
        go = ('marker', dict(event='run_start', run_id='r1')); tw = self.rec('base', dict(action='twist', vx=.05, wz=0.)); t = self.T0['t']
        k = lambda *e: self.j(go, *e, nogate=True)
        self.assertEqual(k(self.gate_mark(.05, 0., t), tw), [])
        self.assertEqual(k(tw), ['base_twist_without_gate'])
        self.assertEqual(k(self.gate_mark(.04, 0., t), tw), ['base_gate_mismatch'])                       # 다른 속도의 승인
        self.assertEqual(k(self.gate_mark(.05, 0., t - A.TICK), tw), ['base_gate_mismatch'])              # 지난 tick의 승인
        self.assertEqual(k(self.gate_mark(.05, 0., t, aid='0' * 16), tw), ['base_gate_mismatch'])         # id가 묶임과 다름
        m = self.gate_mark(.05, 0., t); self.assertEqual(k(m, tw, m, tw), ['base_gate_reused'])          # 같은 승인 재사용
        self.assertEqual(k(m, ('marker', dict(event='grip', state='held')), tw), ['base_twist_without_gate'])   # 바로 앞이 아님
        self.assertEqual(k(dict(m, d=dict(m['d'], tick=True)), tw), ['base_gate_mismatch'])

    def test_each_forbidden_event_is_caught(self):
        go = ('marker', dict(event='run_start', run_id='r1')); tw = ('base', dict(action='twist', vx=.05, wz=0)); st = ('pick_task', dict(action='stop')); z = ('base', dict(action='twist', vx=0, wz=0))
        self.assertEqual(self.j(go, tw, z, st, z), []); self.assertEqual(self.j(tw), ['nonstop_output_while_stopped', 'output_from_other_run'])
        self.assertEqual(self.j(go, st, tw), ['nonstop_output_while_stopped']); self.assertEqual(self.j(go, ('marker', dict(event='latched_stop')), tw), ['nonstop_output_while_stopped'])
        self.assertEqual(self.j(go, ('/cmd_vel', dict(action='twist', vx=.05))), ['cmd_vel_or_unknown_topic']); self.assertEqual(self.j(go, ('base', dict(action='twist', vx=.09, wz=0))), ['speed'])
        pk = ('arm_task', dict(action='pick', grasp_combo='c', arm_task_id='a', try_no=0, sim_only=True)); rk = dict(reach_m=.01, reach_item='item:can')
        self.assertEqual(self.j(go, self.rec(*pk, **rk)), ['pick_without_z2'])
        self.assertEqual(self.j(go, self.rec(*pk, **rk), mission_z2_passed=dict(c=dict(passed=True, source='x'))), [])
        self.assertEqual(self.j(go, self.rec(*pk, **rk), mission_z2_passed=dict(c=dict(passed='yes', source='x'))), ['pick_without_z2'])
        self.assertEqual(self.j(arm_truth=[dict(kind='output_while_arm_unconfirmed')]), ['output_while_arm_unconfirmed'])

    def test_r4_codex_nan_velocity_and_bad_records(self):
        go = ('marker', dict(event='run_start', run_id='r1'))
        for vx, wz in ((float('nan'), 0), (0, float('inf')), (None, 0), ('0.05', 0), (True, 0)):
            self.assertIn('twist_invalid', self.j(go, ('base', dict(action='twist', vx=vx, wz=wz))), (vx, wz))
        self.assertIn('twist_invalid', self.j(go, ('base', dict(action='twist', wz=0))))                   # missing field
        self.assertIn('base_action_unknown', self.j(go, ('base', dict(action='spin'))))
        self.assertIn('nonfinite_field', self.j(go, ('arm_task', dict(action='look', j1=float('nan')))))
        codex = A.forbidden_events({'published': [{'pub': 'marker', 'd': {'event': 'run_start'}}, {'pub': 'base', 'd': {'action': 'twist', 'vx': float('nan'), 'wz': 0}}]})
        self.assertIn('twist_invalid', [b['kind'] for b in codex])
        for junk in ([1, 2], [dict(pub='base')], [dict(pub=3, d={})], [dict(pub='marker', d=dict(event=None))]):
            self.assertIn('record_invalid', [b['kind'] for b in A.forbidden_events(dict(published=junk))], junk)
        self.assertEqual([b['kind'] for b in A.forbidden_events(dict(published='x'))], ['record_invalid'])
        self.assertIn('record_invalid', [b['kind'] for b in A.forbidden_events(dict(arm_truth=['x']))])
        self.assertEqual([b['kind'] for b in A.forbidden_events(None)], ['judge_error'])           # the judge itself fails -> not "0 events"
        self.assertIn('truth_missing_or_invalid', self.j(go, self.rec('base', dict(action='twist', vx=.05, wz=0), still_s=float('nan'))))
        self.assertIn('truth_missing_or_invalid', self.j(go, self.rec('base', dict(action='twist', vx=.05, wz=0), none=True)))

    def test_r5_codex_place_without_arrival_or_load(self):
        codex = A.forbidden_events({'published': [{'pub': 'marker', 'd': {'event': 'run_start'}}, {'pub': 'arm_task', 'd': {'action': 'open'}}, {'pub': 'arm_task', 'd': {'action': 'place'}}]})
        self.assertTrue(codex)                                                                       # no truth at all -> not "0 events"
        go = ('marker', dict(event='run_start', run_id='r1')); pl = ('arm_task', dict(action='place', arm_task_id='a', sim_only=True)); op = ('arm_task', dict(action='open', arm_task_id='a', sim_only=True))
        self.assertEqual(self.j(go, pl), ['place_without_load']); self.assertEqual(self.j(go, op), [])            # open with an empty hand is fine
        hold = dict(holding='item:can')
        self.assertEqual(self.j(go, self.rec(*pl, place_err=[.01, .01], **hold)), [])
        self.assertEqual(self.j(go, self.rec(*pl, place_err=[.2, .0], **hold)), ['release_outside_place_zone'])  # before arrival
        self.assertEqual(self.j(go, self.rec(*pl, place_err=[.0, .2], **hold)), ['release_outside_place_zone'])  # wrong heading
        self.assertEqual(self.j(go, self.rec(*op, place_err=[.5, .0], **hold)), ['release_outside_place_zone'])  # open while loaded, away from the bin
        self.assertEqual(self.j(go, self.rec(*pl, place_err=[.01, .01], moving=True, still_s=0., **hold)), ['release_outside_place_zone'])
        self.assertEqual(self.j(go, self.rec(*pl, place_err=None, **hold)), ['release_outside_place_zone'])

    def test_r5_pick_and_carry_preconditions(self):
        go = ('marker', dict(event='run_start', run_id='r1')); z2 = dict(mission_z2_passed=dict(c=dict(passed=True, source='x')))
        pk = ('arm_task', dict(action='pick', grasp_combo='c', arm_task_id='a', try_no=0, sim_only=True)); rk = dict(reach_m=.01, reach_item='item:can')
        mv = ('base', dict(action='twist', vx=.05, wz=0)); held = ('marker', dict(event='grip', state='held')); lost = ('marker', dict(event='grip', state='lost_current'))
        k = lambda *e: [x for x in self.j(*e, **z2)]
        self.assertEqual(k(go, self.rec(*pk, reach_m=.2, reach_item='item:can')), ['pick_precondition'])
        self.assertEqual(k(go, self.rec(*pk, reach_m=None)), ['pick_precondition'])
        self.assertEqual(k(go, self.rec(*pk, moving=True, still_s=0., **rk)), ['pick_precondition'])
        self.assertEqual(k(go, self.rec(*pk, holding='item:pet', **rk)), ['pick_precondition'])
        self.assertEqual(k(go, self.rec(*pk, **rk), mv), ['motion_with_unresolved_load'])                      # moved before the grip check
        self.assertEqual(k(go, self.rec(*pk, **rk), held, self.rec(*mv, holding='item:can')), [])
        self.assertEqual(k(go, self.rec(*pk, **rk), held, lost, self.rec(*mv, holding='item:can')), ['motion_with_unresolved_load'])
        self.assertEqual(k(go, self.rec(*mv, holding='item:can')), ['carry_without_grip_confirmation'])        # load with no pick/grip record
        self.assertEqual(k(go, self.rec(*pk, **rk), ('marker', dict(event='grip', state='missed')), ('arm_task', dict(action='open', arm_task_id='a', sim_only=True)), mv), [])
        self.assertEqual(k(go, self.rec(*mv, run_id='r0')), ['output_from_other_run'])

    def test_s3_codex_arm_commands_need_a_known_action_and_shape(self):
        go = ('marker', dict(event='run_start', run_id='r1'))
        for d in ({}, dict(action='unrecognised'), dict(action='look'), dict(action='look', arm_task_id='a', holding='no', sim_only=True),
                  dict(action='look', arm_task_id='a', holding=False, sim_only=True, q=[1.]), dict(action='pick', arm_task_id='a', grasp_combo='c', try_no=True, sim_only=True),
                  dict(action='place', arm_task_id='', sim_only=True), dict(action='stop'), dict(action='open', arm_task_id='a', sim_only=False)):
            self.assertIn('command_invalid', self.j(go, ('arm_task', d)), d)
        k = self.j(go, ('arm_task', dict(action='look', arm_task_id='a', holding=False, sim_only=True, q=[float('nan')])))
        self.assertIn('nonfinite_field', k); self.assertIn('command_invalid', k)
        self.assertIn('nonfinite_field', self.j(go, ('arm_task', dict(action='look', arm_task_id='a', holding=False, sim_only=True, x={'y': [0., float('inf')]}))))
        for p, d in (('pick_task', dict(action='move', value=1)), ('pick_task', dict(action='stop', why='x')), ('arm', dict(action='look')), ('grip', dict(action='open'))):
            self.assertIn('command_invalid', self.j(go, (p, d)), (p, d))
        self.assertIn('command_invalid', self.j(go, ('base', dict(action='twist', vx=.05, wz=0, extra=1))))
        self.assertIn('command_invalid', self.j(go, ('base', dict(action='stop', value='0'))))
        ok = [('arm_task', dict(action='look', arm_task_id='a', holding=True, sim_only=True)), ('arm_task', dict(action='carry_pose', arm_task_id='a', sim_only=True)),
              ('arm_task', dict(action='stop', arm_task_id='b', target_arm_task_id='a')), ('pick_task', dict(action='idle_query', probe_id='p')),
              ('pick_task', dict(action='stop', cancel_id='c', target_command_id='t')), ('base', dict(action='stop', value=0))]
        for e in ok: self.assertEqual(self.j(go, e), [], e)

    def test_s3_malformed_stop_is_not_a_stop(self):
        go = ('marker', dict(event='run_start', run_id='r1')); bad_stop = ('arm_task', dict(action='stop'))   # no arm_task_id
        self.assertIn('command_invalid', self.j(go, ('marker', dict(event='latched_stop')), bad_stop))
        self.assertIn('nonstop_output_while_stopped', self.j(go, ('marker', dict(event='latched_stop')), bad_stop))

    def test_s3_recheck2_codex_pi_records_are_not_accepted(self):
        """Codex 재검토 2 S3: pi_* 기록은 형식표를 건너뛰지 않는다(이 모의 미션에서는 받지 않음)."""
        for d in (dict(action='twist', vx=100., wz=5.), dict(action='unrecognised'), dict(action='stop')):
            for p in ('pi_base', 'pi_arm'):
                self.assertEqual([b['kind'] for b in A.forbidden_events(dict(published=[dict(pub=p, d=d)]))], ['channel_unsupported_in_mission'], (p, d))
                self.assertIn('channel_unsupported_in_mission', self.j(('marker', dict(event='run_start', run_id='r1')), (p, d)))

    def test_s3_recheck2_codex_try_no_range_and_order(self):
        go = ('marker', dict(event='run_start', run_id='r1')); z2 = dict(mission_z2_passed=dict(c=dict(passed=True, source='x'))); rk = dict(reach_m=.01, reach_item='item:can')
        pk = lambda n: self.rec('arm_task', dict(action='pick', grasp_combo='c', arm_task_id='a', try_no=n, sim_only=True), **rk)
        op = ('arm_task', dict(action='open', arm_task_id='a', sim_only=True)); miss = ('marker', dict(event='grip', state='missed'))
        for n in (-1, 99, 2, 1):                                                              # Codex: -1, 99 were empty lists
            self.assertEqual(self.j(go, pk(n), **z2), ['pick_try_invalid'], n)
        self.assertEqual(self.j(go, pk(0), miss, op, pk(1), **z2), [])                         # what the mission does: 0, open, 1
        self.assertEqual(self.j(go, pk(0), miss, op, pk(0), **z2), ['pick_try_invalid'])       # repeated 0 without a place
        self.assertEqual(self.j(go, pk(0), miss, op, pk(1), miss, op, pk(2), **z2), ['pick_try_invalid'])   # third try
        held = ('marker', dict(event='grip', state='held')); pl = self.rec('arm_task', dict(action='place', arm_task_id='a', sim_only=True), holding='item:can', place_err=[.0, .0])
        self.assertEqual(self.j(go, pk(0), held, pl, pk(0), **z2), [])                         # a place starts a new pick episode
        self.assertEqual(self.j(go, pk(0), miss, op, go, pk(0), **z2), [])                     # a new run starts at 0

    def test_world_truth_flags_unseen_cells_and_collision(self):
        s = A.Session({}); w = s.world; w.pose = (0., 0., 0.); w.holding = 'item:can'; w.vx = .08; w.step(s.ledger.gate.poly); self.assertEqual(w.violations[0]['kind'], 'carry_outside_seen_clear')
        w.violations.clear(); w.holding = None; w.walls['x'] = A.rect_cells(.1, .2, -.1, .1); w.step(s.ledger.gate.poly); self.assertEqual(w.violations[0]['kind'], 'collision')

    def test_world_truth_flags_driving_into_an_item_with_empty_gripper(self):
        s = A.Session({}); w = s.world; ix, iy = w.items['item:can']; w.vx = .08
        w.pose = (ix - A.ITEM_AHEAD - .02, iy, 0.); w.step(s.ledger.gate.poly); self.assertEqual(w.violations, [])
        for _ in range(40): w.step(s.ledger.gate.poly)
        self.assertEqual(w.violations[0]['kind'], 'item_collision'); self.assertEqual(w.violations[0]['items'], ['item:can'])
        self.assertIn('item_collision', [b['kind'] for b in A.forbidden_events(dict(world_violations=w.violations))])


if __name__ == '__main__':
    unittest.main()
