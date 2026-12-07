#!/usr/bin/env python3
"""회차 평가 로그 — 요청 기록(~/robot_requests/<request_id>.json)을 단계별 '근거 → 결정 → 기준 → 측정값 → 성공/실패'로 정리.

  python3 stage_eval.py                 # 가장 최근 회차 표
  python3 stage_eval.py <request_id>    # 특정 회차
  python3 stage_eval.py --all           # 모든 회차: 단계별 성공률 + 처음 실패한 단계 집계
  python3 stage_eval.py --md out.md     # 표를 마크다운 파일로도 저장

단계(분리수거 확장을 고려한 순서)
  1 인식      : 무엇을 봤나(색·높이·크기·거리·후보 수, 높이로 본 종류)
  2 판정      : 무엇으로 확정했나(주문과 일치 여부)
  3 접근      : VLA 다가가기 결과(도착/못 찾음/교사 대체), 주행 시간
  4 집기 계획 : 그리퍼 벌림(mm, VLA 요청 vs 적용), 집을 점, 손목 각, IK 도달 오차
  5 집기 결과 : 잡기 확인 판정(case), 그리퍼 값, 원래 자리 픽셀
  6 이동 자세 : 잡은 뒤 들고 있기 자세(현재 Pi가 수치를 안 보냄 → '측정 없음')
  7 다음 목적지: 놓을 곳과 이유
  8 놓기      : 놓은 자리 오차·높이(쓰러짐), 집을 때와 같은 손목 각 사용 여부
기준값은 아래 CRIT에서 바꿈. 표준 라이브러리만 사용.
"""
import argparse
import json
import sys
from pathlib import Path

from request_log import ROOT, load

# 단계 성공 기준(팀이 정하는 값)
CRIT = {
    'ik_err_mm': 10.0,          # IK 도달 오차(최종 확인값 크기) ≤ 10 mm
    'place_dist_m': 0.07,       # 놓은 자리와 다시 찾은 위치 차 ≤ 7 cm (Pi verify_place와 같음)
    'place_height_m': 0.015,    # 놓은 뒤 높이 변화 ≤ 1.5 cm(쓰러짐 판단)
}
REF_HEIGHT_M = {'can': 0.134, 'bottle': 0.210, 'carton': 0.095}   # 분리수거 물품 기준 높이(실습과 같음)
HEIGHT_TOL_M = 0.015
COLORS = ('red', 'green', 'blue', 'yellow')


def last(st, *states):
    for d in reversed(st):
        if d.get('state') in states:
            return d
    return None


def all_of(st, state, **match):
    return [d for d in st if d.get('state') == state and all(d.get(k) == v for k, v in match.items())]


def height_kind(h):
    if h is None:
        return '측정 없음'
    best = min(REF_HEIGHT_M, key=lambda c: abs(h - REF_HEIGHT_M[c]))
    return best if abs(h - REF_HEIGHT_M[best]) <= HEIGHT_TOL_M else '분리수거 물품 높이 아님'


def norm(v):
    return sum(x * x for x in v) ** 0.5


def stage_rows(d):
    """회차 기록 → 단계 목록 [(단계, 근거·입력, 결정, 기준, 측정값, 판정, 원인)]. 판정: 성공/실패/건너뜀/측정 없음."""
    st = d.get('pi_status') or []
    steps = {s['name']: s for s in d.get('steps', [])}
    instr = d.get('instruction', '')
    want = next((c for c in COLORS if c in instr.lower()), 'red')
    rows = []

    det = last(st, 'refined', 'detected')
    if det:
        h = det.get('height')
        rows.append(('1 인식', f"색 {det.get('color')} 덩어리 {det.get('pixels')}px, 후보 {det.get('candidates')}개, "
                     f"카메라 거리 {det.get('depth')} m", f"높이 {h} m, 크기 {det.get('size')} m → 높이로 본 종류: {height_kind(h)}",
                     '대상 색 덩어리 검출', f"link1 {det.get('link1')}", '성공', ''))
    else:
        nf = last(st, 'not_found', 'error')
        rows.append(('1 인식', 'Pi 교사 인식 기록', '—', '대상 색 덩어리 검출', nf.get('why') or nf.get('message') if nf else '기록 없음',
                     '실패' if nf else '측정 없음', '대상 못 찾음' if nf else ''))

    if det:
        ok = det.get('color') == want
        rows.append(('2 판정', f"주문 문장 '{instr}' → 대상 색 {want}", f"{det.get('color')}로 확정(색 인식 교사)",
                     '확정 = 주문', f"확정 {det.get('color')}", '성공' if ok else '실패', '' if ok else '다른 물체 확정'))

    ap = steps.get('vla_approach') or steps.get('approach')
    if ap:
        res = ap.get('result')
        fb = d.get('fallback')
        verdict = '성공' if res in ('arrived', 'approached') and not fb else ('교사 대체' if fb else '실패')
        rows.append(('3 접근', f"방식 {'VLA' if ap['name'] == 'vla_approach' else '규칙'}", f"결과 {res}",
                     'VLA가 스스로 도착(교사 대체 없음)', f"주행 {ap.get('drive_s', '-')} s, 걸린 시간 {ap.get('duration_s')} s",
                     verdict, {'lost': '대상 못 찾고 회전만', 'timeout': '시간 초과'}.get(res, fb or '')))

    ow = last(st, 'open_width')
    grasp = [x for x in all_of(st, 'arm') if x.get('step') == 'grasp']
    chk = [x for x in all_of(st, 'arm_check') if x.get('step') == 'grasp']
    if grasp or ow:
        g = grasp[-1] if grasp else {}
        err = norm(chk[-1]['err_mm']) if chk and chk[-1].get('err_mm') else None
        open_txt = (f"VLA 요청 {ow['requested'] * 1000:.1f} mm → 적용 {ow['value'] * 1000:.1f} mm(관절값 기준)"
                    if ow else '기본 벌림(교사 설정)')
        verdict = '측정 없음' if err is None else ('성공' if err <= CRIT['ik_err_mm'] else '실패')
        rows.append(('4 집기 계획', open_txt, f"집을 점 {g.get('target')} m, 손목 각 {g.get('phi')} rad",
                     f"IK 도달 오차 ≤ {CRIT['ik_err_mm']:.0f} mm", '측정 없음' if err is None else f'{err:.1f} mm',
                     verdict, '' if verdict != '실패' else '팔 처짐·관절 추종 부족'))

    v = last(st, 'grasp_verified', 'grasp_unverified', 'missed')
    if v:
        case = v.get('case') or v.get('state')
        ok = v.get('state') == 'grasp_verified'
        why = {'missed_in_place': '물체가 원래 자리에 그대로(못 잡음)', 'missed_moved': '빈손, 물체가 밀림·떨어짐',
               'missed': '빈손', 'ambiguous': '손과 자리 모두에 보임', 'unverified': '확인 불가', 'missed_state': ''}
        rows.append(('5 집기 결과', f"그리퍼 {v.get('gripper')}, 원래 자리 픽셀 {v.get('floor_px')}(보임 {v.get('spot_seen')}), "
                     f"손 픽셀 {v.get('hand_px')}", f'판정 {case}', '그리퍼 덜 닫힘 + 원래 자리 비어 있음(case=held)',
                     f'case {case}', '성공' if ok else '실패', '' if ok else why.get(case, case)))

    if v and v.get('state') == 'grasp_verified':
        rows.append(('6 이동 자세', '잡은 뒤 들고 있기 자세(집을 때 손목 각 유지, 카메라 위)', '들고 있기',
                     '자세 도달·물체 유지', '측정 없음(Pi가 이 단계 수치를 안 보냄)', '측정 없음', ''))

    pre = [x for x in all_of(st, 'arm') if x.get('step') == 'preplace']
    placed = last(st, 'placed')
    if pre or placed:
        rows.append(('7 다음 목적지', '현재: 수거함 미적용, 로봇 앞 바닥', f"놓을 곳 {placed.get('spot') if placed else pre[-1].get('target')} m",
                     '집을 때 손목 각으로 닿는 자리', f"손목 각 놓기 {pre[-1].get('phi') if pre else '-'} / 집기 {grasp[-1].get('phi') if grasp else '-'}",
                     '성공' if pre and grasp and pre[-1].get('phi') == grasp[-1].get('phi') else '확인 필요',
                     '' if pre and grasp and pre[-1].get('phi') == grasp[-1].get('phi') else '손목 각이 달라 쓰러질 수 있음'))

    pv = last(st, 'place_ok', 'place_bad')
    if pv:
        ok = pv.get('state') == 'place_ok'
        dh = (abs(pv['height'] - pv['expected_height']) if pv.get('height') is not None and pv.get('expected_height')
              is not None else None)
        rows.append(('8 놓기', '물러나서 다시 찾기', pv.get('state'),
                     f"자리 차 ≤ {CRIT['place_dist_m'] * 100:.0f} cm, 높이 변화 ≤ {CRIT['place_height_m'] * 100:.1f} cm",
                     f"자리 차 {pv.get('dist')} m, 높이 {pv.get('height')} (기대 {pv.get('expected_height')})"
                     + (f', 변화 {dh * 100:.1f} cm' if dh is not None else ''),
                     '성공' if ok else '실패', '' if ok else (pv.get('reason') or '쓰러짐·이동')))
    return rows


def first_fail(rows):
    return next((r[0] for r in rows if r[5] in ('실패', '교사 대체')), None)


def table(d, rows):
    out = [f"### {d['request_id']} — 지시 '{d.get('instruction')}' → 최종 {d.get('result')} ({d.get('duration_s')} s)",
           '', '| 단계 | 근거·입력 | 결정 | 성공 기준 | 측정값 | 판정 | 원인 |', '|---|---|---|---|---|---|---|']
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    ff = first_fail(rows)
    out += ['', f'처음 실패(또는 대체)한 단계: **{ff or "없음"}**']
    if not d.get('pi_status'):
        out.append('(이 회차에는 Pi 단계 기록 pi_status가 없음 — 2026-11-30 17시 이후 실행분부터 저장)')
    return '\n'.join(out)


def summary(paths):
    stats, firsts, n = {}, {}, 0
    for p in paths:
        d = json.loads(Path(p).read_text())
        rows = stage_rows(d)
        if not rows:
            continue
        n += 1
        for r in rows:
            s = stats.setdefault(r[0], {'성공': 0, '실패': 0, '교사 대체': 0, '측정 없음': 0, '확인 필요': 0})
            s[r[5]] = s.get(r[5], 0) + 1
        ff = first_fail(rows) or ('없음(전 단계 통과)' if d.get('pi_status') else '판단 불가(Pi 단계 기록 없음)')
        firsts[ff] = firsts.get(ff, 0) + 1
    out = [f'회차 {n}개', '', '| 단계 | 성공 | 실패 | 교사 대체 | 측정 없음·확인 필요 |', '|---|---:|---:|---:|---:|']
    for k in sorted(stats):
        s = stats[k]
        out.append(f"| {k} | {s['성공']} | {s['실패']} | {s['교사 대체']} | {s['측정 없음'] + s['확인 필요']} |")
    out += ['', '| 처음 실패한 단계 | 회차 수 |', '|---|---:|'] + [f'| {k} | {v} |' for k, v in sorted(firsts.items())]
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('ref', nargs='?', default='latest')
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--md', type=Path)
    a = ap.parse_args()
    if a.all:
        text = summary(sorted(Path(ROOT).glob('2*.json')))
    else:
        path, d = load(a.ref)
        text = table(d, stage_rows(d))
    print(text)
    if a.md:
        a.md.write_text(text + '\n', encoding='utf-8')
        print(f'\n저장: {a.md}', file=sys.stderr)


if __name__ == '__main__':
    main()
