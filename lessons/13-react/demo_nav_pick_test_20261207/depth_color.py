#!/usr/bin/env python3
"""PC에서 실행: 기록 사진의 16-bit depth(_depth.png, mm)를 보기용 컬러(_depth_color.jpg)로 만든다.
원본 _depth.png는 그대로 둔다(자료용 mm 값). 가까움=빨강 … 멀리=파랑, 0(측정 없음)=검정.
기본은 사진마다 범위 자동(측정값 2~98%), --near/--far를 주면 고정 범위(사진끼리 색 비교용). 범위는 그림 아래에 적힌다.
사용: python3 depth_color.py <폴더...> [--near 0.15] [--far 1.5]
"""
import argparse, glob, os
import cv2
import numpy as np

ap = argparse.ArgumentParser(); ap.add_argument('dirs', nargs='+')
ap.add_argument('--near', type=float); ap.add_argument('--far', type=float)
ap.add_argument('--redo', action='store_true', help='이미 있는 컬러도 다시 만듦')
a = ap.parse_args()
n = 0
for d in a.dirs:
    for f in sorted(glob.glob(os.path.join(d, '*_depth.png'))):
        out = f[:-len('_depth.png')] + '_depth_color.jpg'
        if os.path.exists(out) and not a.redo:
            continue
        z = cv2.imread(f, cv2.IMREAD_UNCHANGED)
        if z is None or z.dtype != np.uint16:
            continue
        m = z.astype(np.float32) / 1000.0
        v = m[z > 0]
        near, far = (a.near, a.far) if a.near is not None and a.far is not None else \
            ((float(np.percentile(v, 2)), float(np.percentile(v, 98))) if v.size else (0.15, 1.5))
        far = max(far, near + 0.05)
        t = np.clip((m - near) / (far - near), 0, 1)
        img = cv2.applyColorMap((255 - t * 255).astype(np.uint8), cv2.COLORMAP_TURBO)   # 가까움=빨강, 멀리=파랑
        img[z == 0] = 0
        cv2.putText(img, f'red {near:.2f} m ... blue {far:.2f} m, black = no depth', (8, img.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imwrite(out, img, [cv2.IMWRITE_JPEG_QUALITY, 90]); n += 1
print(f'컬러 depth {n}장 만듦')
