#!/usr/bin/env python3
"""결속건 공구 끝 기구학 — 임의 건각의 스테이지 좌표, 배근 대각 건각 (2026-11-18 추가).

## 왜
지금은 자세(1~4)마다 캘리(`stage_camera.yaml` A·b)가 따로 있어 **그 네 각도에서만** 결속할 수 있다.
집게를 배근 **대각**에 맞추려면 자세 각도에서 조금 벗어난 건각이 필요하다 — 그때의 스테이지 좌표를
**공구 끝이 같은 자리에 오도록** 기구학으로 옮긴다 (yaw 축 둘레로 공구 끝이 원을 그린다, 반경 ≈79mm).

## 상수
`rebar_base_control/config/tool_kinematics.yaml` (공구별). 차이만 쓰므로 tip−yaw 벡터와 k_yaw 가 핵심이다.
2026-11-17 실장비 4자세 캘리 b 로 맞췄을 때 자세 간 잔차 최대 2.2mm (RB611T).

## 쓰는 법
    kin = ToolKinematics.load()                      # active 공구
    g = kin.diag_gun(bar_stage_deg, near_gun=-16.6)   # 1번 자세 근처의 대각 건각
    X2, Y2 = kin.stage_for_gun(X1, Y1, g1=-16.6, g2=g) # 같은 공구 끝을 g 로 묶을 스테이지 XY
"""
import math
import os

import yaml


def _config_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('rebar_base_control'), 'config', 'tool_kinematics.yaml')
    except Exception:
        return os.path.join(os.path.dirname(__file__), '..', '..', 'rebar_base_control', 'config', 'tool_kinematics.yaml')


class ToolKinematics:
    def __init__(self, cfg, name):
        self.name = name
        self.yaw_axis = [float(v) for v in cfg['yaw_axis']]
        self.tip = [float(v) for v in cfg['tip']]
        self.y_cad = float(cfg['y_cad'])
        self.k = float(cfg['k_yaw'])
        self.g0 = float(cfg['gun_cad'])
        self.jaw0 = float(cfg.get('jaw_axis_cad_deg', -135.0))
        self.tip_h0 = float(cfg.get('tip_h0_mm', float('nan')))

    @classmethod
    def load(cls, tool=None, path=None):
        d = yaml.safe_load(open(path or _config_path(), encoding='utf-8')) or {}
        name = tool or d.get('active')
        return cls(d['tools'][name], name)

    # ---- 기본 ----------------------------------------------------------------
    def head_deg(self, gun):
        return self.k * (gun - self.g0)

    def tip_offset(self, gun):
        """yaw 축 → 공구 끝 (로봇 프레임 mm)."""
        t = math.radians(self.head_deg(gun)); c, s = math.cos(t), math.sin(t)
        vx, vy = self.tip[0] - self.yaw_axis[0], self.tip[1] - self.yaw_axis[1]
        return c * vx - s * vy, s * vx + c * vy

    def fk(self, X, Y, gun):
        """스테이지 X·Y + 건각 → 공구 끝 xy (로봇 프레임 mm)."""
        ox, oy = self.tip_offset(gun)
        return self.yaw_axis[0] + ox + X, self.yaw_axis[1] + oy + (self.y_cad - Y)

    def ik(self, x, y, gun):
        ox, oy = self.tip_offset(gun)
        return x - self.yaw_axis[0] - ox, self.y_cad - (y - self.yaw_axis[1] - oy)

    def stage_for_gun(self, X1, Y1, g1, g2):
        """건각 g1 에서 (X1, Y1) 로 묶던 공구 끝을 g2 로 묶을 스테이지 X·Y."""
        return self.ik(*self.fk(X1, Y1, g1), g2)

    # ---- 배근 대각 --------------------------------------------------------------
    def jaw_axis_deg(self, gun):
        """집게 축 방향 (로봇 프레임, deg)."""
        return self.jaw0 + self.head_deg(gun)

    def diag_gun(self, bar_stage_deg, near_gun, span=40.0):
        """집게 축이 배근 대각(배근 ±45°)이 되는 건각 중 near_gun 에 가장 가까운 것.

        bar_stage_deg: 배근 한 방향의 스테이지 X 기준 각 (스테이지 좌표는 Y 가 로봇 −y 라 부호가 뒤집힌다).
        """
        bar_robot = -bar_stage_deg
        best = None
        per = 90.0 / self.k                                  # 대각은 90° 주기 → 건각으로 90/k
        for m in range(-int(span / per) - 2, int(span / per) + 3):
            head = (bar_robot + 45.0 + 90.0 * m) - self.jaw0
            g = head / self.k + self.g0
            if best is None or abs(g - near_gun) < abs(best - near_gun):
                best = g
        return best

    def diag_dev_deg(self, gun, bar_stage_deg):
        """그 건각에서 집게 축이 대각에서 벗어난 각 (−45~45)."""
        return ((self.jaw_axis_deg(gun) - (-bar_stage_deg)) % 90.0) - 45.0
