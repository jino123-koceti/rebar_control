#!/usr/bin/env python3
"""자세별 캘리(stage_camera.yaml b)로 공구 끝 기구학 상수(tip, k_yaw)를 맞춘다 — 공구 교체 후 캘리를 다시 모았을 때.

같은 교차점을 자세 p 로 묶는 스테이지 좌표 차이는 b_p 차이에 그대로 들어 있다 (A 는 자세 공통).
공구 끝 = yaw 축 + R(k·(건각_p − gun_cad))·(tip − yaw 축) + (X, Y_CAD − Y) 가 자세에 상관없이 같도록 맞춘다.
gun_cad 는 고정한다 (시뮬 메시 자세와 맞추기 위해) — tip 과 k 만 푼다.

    python3 tools/calib/fit_tool_kinematics.py [--cal data/calibration/stage_camera.yaml] [--tool rb441t]
출력: 자세별 잔차와 tool_kinematics.yaml 에 넣을 tip / k_yaw
"""
import argparse
import math
import os

import numpy as np
import yaml
from scipy.optimize import least_squares

ap = argparse.ArgumentParser()
here = os.path.dirname(os.path.abspath(__file__))
ap.add_argument('--cal', default=os.path.join(here, '..', '..', 'data', 'calibration', 'stage_camera.yaml'))
ap.add_argument('--tools', default=os.path.join(here, '..', '..', 'src', 'rebar_base_control', 'config', 'tool_kinematics.yaml'))
ap.add_argument('--axes', default=os.path.join(here, '..', '..', 'src', 'rebar_base_control', 'config', 'axes.yaml'))
ap.add_argument('--tool', default=None)
a = ap.parse_args()
T = yaml.safe_load(open(a.tools)); tool = a.tool or T['active']; c = T['tools'][tool]
ax = yaml.safe_load(open(a.axes))


def find(d, k):
    if isinstance(d, dict):
        if k in d:
            return d[k]
        for v in d.values():
            r = find(v, k)
            if r is not None:
                return r


GUN = {int(k): float(v) for k, v in find(ax, 'pose_offset_from_noon_gun_deg').items()}
cal = yaml.safe_load(open(a.cal))
B = {int(p): np.array(v['b'], float) for p, v in cal['poses'].items()}
P = sorted(p for p in B if p in GUN)
ya, ycad, g0 = np.array(c['yaw_axis'], float), float(c['y_cad']), float(c['gun_cad'])


def res(q):
    vx, vy, k, cx, cy = q
    out = []
    for p in P:
        t = math.radians(k * (GUN[p] - g0))
        ox, oy = math.cos(t) * vx - math.sin(t) * vy, math.sin(t) * vx + math.cos(t) * vy
        out += [B[p][0] + ya[0] + ox - cx, ycad - B[p][1] + ya[1] + oy - cy]
    return out


v0 = np.array(c['tip'], float) - ya
r = least_squares(res, [v0[0], v0[1], float(c['k_yaw']), 0, 0])
e = np.hypot(*np.array(res(r.x)).reshape(-1, 2).T)
e0 = np.hypot(*np.array(res([v0[0], v0[1], float(c['k_yaw']), *r.x[3:]])).reshape(-1, 2).T)
print(f"공구 {tool}: 자세 {P}, 지금 상수 잔차 {np.round(e0, 2)} → 맞춘 뒤 {np.round(e, 2)} (최대 {e.max():.2f}mm)")
print(f"    tip: [{ya[0] + r.x[0]:.1f}, {ya[1] + r.x[1]:.1f}]")
print(f"    k_yaw: {r.x[2]:.3f}")
