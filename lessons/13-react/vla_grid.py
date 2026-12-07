#!/usr/bin/env python3
"""격자 영상 특징 — SmolVLM2 영상 토큰을 위치별로 남겨 VLA가 '어디에' 있는지 보게 함.

문제: 기존 VLA 입력은 SmolVLM의 마지막(문장 끝) 토큰 하나. 오프라인 탐침에서 이 특징으로 빨강의
      좌우 위치를 거의 못 맞힘(R²≈0) → 조향(회전)을 못 배우고 전진만 함.
방법: 같은 한 번의 forward에서 영상 토큰 64개(512×512 → 8×8 격자, 행 우선)를 꺼내 2×2씩 묶어 4×4 격자로 평균.
      SmolVLM은 그대로 고정(추가 학습·추가 GPU 메모리 없음), 추론 시간도 거의 같음.

  특징 추출(PC, 시연 → npz):
    PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" HF_HUB_OFFLINE=1 \\
      ~/IsaacLab/.venv/bin/python vla_grid.py extract ~/pick_demos_real ~/pick_runs/offline/grid_320.npz
  (실행 때와 같게 시연 사진을 가로 320으로 줄여서 넣음 — Pi JPEG 중계와 같은 크기)
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'learning'))
from actions import normalized  # noqa: E402
import policy as P  # noqa: E402

GRID = 4                 # 4×4 구역
LAYERS = (16, 32)        # 중간층·마지막층(hidden_states 번호, 0=임베딩)


class GridEncoder(P.Encoder):
    """policy.Encoder와 같은 전처리(한 장 512) + 영상 토큰 격자 평균."""

    def __init__(self, device):
        super().__init__('vla', device)
        self.image_token = self.model.config.image_token_id

    @torch.inference_mode()
    def features(self, image, task, state):
        """→ (state7 정규화, 마지막 토큰 960, {층: 격자 [GRID*GRID, 960]})"""
        msg = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': task}]}]
        prompt = self.processor.apply_chat_template(msg, add_generation_prompt=True, tokenize=False)
        batch = self.processor(text=prompt, images=[image.convert('RGB')], return_tensors='pt').to(self.device)
        out = self.model(**batch.to(dtype=self.model.dtype), use_cache=False, output_hidden_states=True)
        pos = (batch['input_ids'][0] == self.image_token).nonzero().flatten()
        side = int(round(len(pos) ** 0.5))
        assert side * side == len(pos) and side % GRID == 0, f'영상 토큰 {len(pos)}개 — 격자로 못 나눔'
        k = side // GRID
        grids = {}
        for L in LAYERS:
            t = out.hidden_states[L][0, pos].float().reshape(GRID, k, GRID, k, -1)   # 행 우선 8×8 → 4×2×4×2
            grids[L] = t.mean((1, 3)).reshape(GRID * GRID, -1)
        last = out.last_hidden_state[0, -1].float()
        return np.asarray(normalized(state), np.float32), last.cpu().numpy(), {L: g.cpu().numpy() for L, g in grids.items()}


def extract(data, out, width, device):
    from PIL import Image
    eps = sorted(p.parent for p in Path(data).glob('*/episode.json'))
    enc = GridEncoder(device)
    S, LAST, G, Y, EP, TASK = [], [], {L: [] for L in LAYERS}, [], [], []
    for i, e in enumerate(eps):
        meta = json.loads((e / 'episode.json').read_text())
        rows = [json.loads(l) for l in (e / 'frames.jsonl').read_text().splitlines()]
        for r in rows:
            with Image.open(e / r['image']) as im:
                im = im.convert('RGB')
                if width and im.width > width:
                    im = im.resize((width, round(im.height * width / im.width)), Image.BILINEAR)
                s, last, g = enc.features(im, meta['instruction'], r['state'])
            S.append(s)
            LAST.append(last.astype(np.float16))
            for L in LAYERS:
                G[L].append(g[L].astype(np.float16))
            Y.append(normalized(np.array(r['action'])))
            EP.append(i)
            TASK.append(meta['instruction'])
        print(f'특징 {i + 1}/{len(eps)} {e.name} ({len(rows)}프레임)', flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, state=np.stack(S), last=np.stack(LAST), y=np.stack(Y).astype(np.float32), ep=np.array(EP),
             task=np.array(TASK), names=np.array([e.name for e in eps]), width=width,
             **{f'grid{L}': np.stack(G[L]) for L in LAYERS})
    print(f'저장: {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    e = sub.add_parser('extract')
    e.add_argument('data', type=Path)
    e.add_argument('out', type=Path)
    e.add_argument('--width', type=int, default=320)
    e.add_argument('--device', default='cuda')
    a = ap.parse_args()
    if a.cmd == 'extract':
        extract(a.data, a.out, a.width, a.device)


if __name__ == '__main__':
    main()
