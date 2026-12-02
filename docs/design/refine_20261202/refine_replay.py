#!/usr/bin/env python3
"""후보정 v2 오프라인 재현 (모터 없음) — 저장된 recal 장면으로 장비 refine(v1) 과 v2 를 비교하고 그림을 남긴다.

    cd ~/ros2_ws/src/rebar_control
    python3 ~/ros2_ws/docs/refine_20261202/refine_replay.py data/calibration/recal_20261202/scene_160901

출력: 교차점별 이동량(mm·px), 실패 사유, <장면>/refine_replay.png (노란 + 모델, 빨강 v1, 초록 v2)
"""
import json, os, sys
import cv2
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.getcwd(), 'src', 'rebar_vision'))
sys.path.insert(0, HERE)
from rebar_vision.grid_refine import frame_model, refine          # noqa: E402  (장비 코드 그대로)
from refine_v2_proposed import refine_local                      # noqa: E402

POLY = [430, 70, 900, 70, 1030, 580, 260, 580]; GUN = (590, 0, 920, 230)   # teleop.launch.py 와 같게
for sc in sys.argv[1:]:
    D = cv2.imread(os.path.join(sc, 'depth_u16.png'), -1).astype(np.float32)
    im = cv2.imread(os.path.join(sc, 'color.png')); m = json.load(open(os.path.join(sc, 'meta.json')))
    k = m['color_intrinsics']; K = (k['fx'], k['fy'], k['cx'], k['cy']); fx, fy, cx, cy = K
    mask = np.zeros(D.shape, np.uint8); cv2.fillPoly(mask, [np.array(POLY, np.int32).reshape(-1, 2)], 1)
    mask[GUN[1]:GUN[3], GUN[0]:GUN[2]] = 0
    fm, why = frame_model(D, K, roi_mask=mask, roi_u=(0, 10 ** 9), refine_plane=True, auto_band=True)
    if fm is None:
        print(sc, '평면 실패:', why); continue
    print(f"{sc}: 상부근 hb {fm['hb']:.1f}mm, 띠 {np.round(fm.get('band', (0, 0)), 1)}")
    proj = lambda p: (int(fx * p[0] / p[2] + cx), int(fy * p[1] / p[2] + cy))
    for d in m['detections']:
        if d.get('not_crossing'):
            continue
        u, v = d['u'], d['v']; p = np.array(d['cam'], float)
        r1 = refine(fm, p)
        r2, info = refine_local(D, K, fm, u, v)
        cv2.drawMarker(im, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
        s1 = '실패' if r1 is None else f'{np.linalg.norm(r1 - p):5.1f}mm'
        if r1 is not None:
            cv2.drawMarker(im, proj(r1), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 16, 2)
        if r2 is not None:
            q = r2 - 8.0 * fm['n']                     # 표시는 가로근 중심 높이(윗면 −8mm) 로 — 화면에서 교차점에 맞게 보인다
            cv2.drawMarker(im, proj(q), (0, 255, 0), cv2.MARKER_TILTED_CROSS, 20, 3)
            uu, vv = proj(q); s2 = f'{info:5.1f}mm ({uu - u:+d},{vv - v:+d})px'
        else:
            s2 = f'실패 ({info})'
        print(f"  #{d['idx']:2d} ({u:4d},{v:3d})  v1 {s1:>9s} | v2 {s2}")
    cv2.imwrite(os.path.join(sc, 'refine_replay.png'), im)
