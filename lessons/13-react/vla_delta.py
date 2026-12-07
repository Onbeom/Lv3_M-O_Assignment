#!/usr/bin/env python3
"""변화량(Δ) 목표 VLA — 관절·그리퍼를 '현재 상태에서 얼마나 움직일지'로 예측(오프라인 교차검증에서 절대 목표보다 우수).

학습(PC):
  PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 \
    ~/IsaacLab/.venv/bin/python vla_delta.py ~/pick_runs/offline/features.npz ~/pick_runs/real-pick-vla-delta.pt
  (features.npz는 vla_offline_eval.py가 만든 SmolVLM 특징 캐시. 새 시연을 추가했으면 그 스크립트를 먼저 다시 실행)
실행: vla_run.py가 체크포인트 종류를 보고 자동으로 이 클래스를 사용.
"""
import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'learning'))
from actions import LOW, HIGH, normalized  # noqa: E402

SC = np.array([1, 1, 1.0, 1.6, 1.6, 1.6, 0.03], np.float32)   # Δ 정규화 범위(전진·회전은 절대값 그대로)
CFG = dict(epochs=100, soft=3.0, expect=True)


def phys(v):
    return LOW + (np.asarray(v) + 1) * (HIGH - LOW) / 2


def future_labels(y, x, ep, k):
    """관절·그리퍼 정답을 'k 프레임 뒤 실제 상태'로 바꿈(교안 방식). 교사 명령은 목표 자세로 한 번에 뛰는
    계단 값이라 그대로 따라 배우면 닫는 시점·위치가 크게 어긋남(오프라인 폐루프 모의로 확인). 바퀴는 그대로."""
    if not k:
        return y
    y = y.copy()
    for e in np.unique(ep):
        m = np.flatnonzero(ep == e)
        fut = np.minimum(np.arange(len(m)) + k, len(m) - 1)
        y[m, 2:] = x[m[fut], 2:7]
    return y


def departure_idle(y, x, ep):
    """교사가 멈춰 있다가(인식·재측정 대기) 다시 '바퀴로' 출발하는 직전 대기 프레임 = True.
    이 프레임은 '보이는 것은 같은데 정답은 0'이라 모델이 출발을 망설이게 만듦(오프라인: 빼면 출발 79%→86%).
    팔 동작 직전 대기(=도착해서 멈춤)는 남겨 '도착하면 멈춤'은 계속 배움."""
    Yp, Sp = phys(y), phys(x[:, :7])
    wheel = (np.abs(Yp[:, 0]) > 0.01) | (np.abs(Yp[:, 1]) > 0.01)
    moving = wheel | (np.abs(Yp[:, 2:6] - Sp[:, 2:6]).max(1) > 0.03) | (np.abs(Yp[:, 6] - Sp[:, 6]) > 0.003)
    still = (np.abs(Sp[:, 0]) < 0.01) & (np.abs(Sp[:, 1]) < 0.02)
    out = np.zeros(len(y), bool)
    for e in np.unique(ep):
        nxt = None
        for i in np.flatnonzero(ep == e)[::-1]:
            if moving[i]:
                nxt = 'wheel' if wheel[i] else 'arm'
            elif still[i] and nxt == 'wheel':
                out[i] = True
    return out


def to_delta(y, x):
    """정규화 행동 y, 특징 x(앞 7개 = 정규화 상태) → Δ 정규화 목표."""
    s, a = phys(x[:, :7]), phys(y)
    d = np.concatenate([y[:, :2], (a[:, 2:] - s[:, 2:]) / SC[2:]], 1)
    return np.clip(d, -1, 1).astype(np.float32)


class DeltaPolicy:
    """vla_run.py에서 Policy 대신 사용: predict(image, task, state) → 실제 단위 행동 7개."""

    def __init__(self, path, device):
        import policy as P
        import vla_offline_eval as V
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data.get('target') != 'delta':
            raise ValueError('Δ 체크포인트가 아님')
        self.cfg = data['cfg']
        self.sc = np.array(data['sc'], np.float32)
        self.encoder = P.Encoder('vla', device)
        self.head = V.make_head(self.encoder.size, self.cfg).to(device).eval()
        self.head.load_state_dict(data['weights'])
        self.device, self.V = device, V

    @torch.inference_mode()
    def predict(self, image, task, state):
        f = self.encoder(image, task, state).cpu().numpy()[None].astype(np.float32)
        d = self.V.predict(self.head, f, self.device, self.cfg)[0]
        out = phys(np.concatenate([d[:2], normalized(state)[2:]]))       # 전진·회전 절대 + 관절 자리(임시)
        out[2:] = np.asarray(state, np.float32)[2:] + d[2:] * self.sc[2:]  # 관절·그리퍼 = 현재 + Δ
        return out


def main():
    import argparse
    import vla_offline_eval as V
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('features', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--drop-idle', action='store_true', help='바퀴 출발 직전 대기 프레임을 학습에서 뺌')
    ap.add_argument('--future', type=int, default=0, help='관절·그리퍼 정답을 N 프레임(5 Hz) 뒤 상태로(0=교사 명령 그대로)')
    a = ap.parse_args()
    z = np.load(a.features, allow_pickle=True)
    x, y = z['x'].astype(np.float32), z['y']
    keep = ~departure_idle(y, x, z['ep']) if a.drop_idle else np.ones(len(y), bool)
    y = future_labels(y, x, z['ep'], a.future)
    x, y = x[keep], y[keep]
    print(f'학습 프레임 {len(x)} (뺀 대기 {int((~keep).sum())})')
    model = V.fit(x, to_delta(y, x), CFG, a.device)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(target='delta', cfg=CFG, sc=SC.tolist(), weights=model.state_dict(), future=a.future, drop_idle=a.drop_idle,
                    episodes=[str(n) for n in z['names']], frames=int(len(x))), a.out)
    print(f'저장: {a.out} (시연 {len(z["names"])}개, {len(x)}프레임)')


if __name__ == '__main__':
    main()
