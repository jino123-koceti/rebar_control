"""UWB 위치를 **장비에서** 푼다 — 태그가 낸 앵커별 거리 + 화면에서 넣은 앵커 좌표. 2026-12-20

왜 (사용자 결정 2026-12-20, B안):
  앵커 좌표는 원래 앵커 플래시에 있고, 태그가 그걸로 위치를 푼다(`apg`). 현장마다 앵커
  위치가 바뀌면 앵커를 하나씩 USB 로 꽂아 `aps` 를 넣어야 했다. 여기서는 거리만 받고
  좌표는 UI 값으로 푼다 — 앵커를 건드리지 않고 화면에서 바꾼다.
덤:
  - 앵커별 거리를 따로 거른다. 12/18 실측에서 **원점 앵커 거리만** 0.2~0.55 m 길게
    튀었다(가림·반사). 위치에서 거르면 한 앵커의 튐이 위치 전체를 민다.
  - 앵커가 4개 이상이면 잔차가 가장 큰 하나를 빼고 다시 푼다.

거리 → 수평거리: 태그와 앵커 높이가 달라 경사거리다. 높이차 dz 는
  ① 지정값(>= 0) 또는 ② 자동: 3D 로 풀어 나온 |z| 의 중앙값(앵커가 한 평면이면
  z 부호를 못 정하므로 크기만 쓴다).
"""
import math

import numpy as np


def parse_anchor_cfg(items):
    """['3202:0,0,0', '27CC:5.1,0,0'] → {'3202': (0.0, 0.0, 0.0), ...}. 틀린 줄은 ValueError."""
    out = {}
    for it in items or []:
        it = str(it).strip()
        if not it:
            continue
        a, _, xyz = it.partition(':')
        v = [float(t) for t in xyz.split(',')]
        if len(v) == 2:
            v.append(0.0)
        if len(v) != 3 or not a.strip():
            raise ValueError(f'앵커 좌표 형식: "주소:x,y,z" — {it!r}')
        out[a.strip().upper()[-4:]] = tuple(v)
    return out


def parse_dist(line):
    """`lec` 한 줄 → ({주소: (x, y, z, 거리)}, (x, y, z, qf) 또는 None). 깨졌으면 None.

    DIST,3,AN0,3202,0.00,0.00,0.00,2.41,AN1,27CC,5.10,0.00,0.00,3.02,...,POS,1.98,0.98,0.99,51
    """
    t = [s.strip() for s in line.strip().split(',')]
    if len(t) < 2 or t[0] != 'DIST':
        return None
    try:
        n = int(t[1])
        an = {}
        for i in range(n):
            b = 2 + 6 * i
            if not t[b].startswith('AN'):
                return None
            addr = t[b + 1].upper()[-4:]
            x, y, z, d = (float(v) for v in t[b + 2:b + 6])
            an[addr] = (x, y, z, d)
        pos = None
        k = 2 + 6 * n
        if len(t) >= k + 5 and t[k] == 'POS':
            pos = (float(t[k + 1]), float(t[k + 2]), float(t[k + 3]), int(float(t[k + 4])))
        return an, pos
    except (ValueError, IndexError):
        return None


class RangeFilter:
    """앵커 하나의 거리. 최근 n 개 중앙값에서 gate 넘게 벗어나면 버린다.
    연속으로 k 번 벗어나면 진짜 이동으로 보고 받아들인다 (창을 새로 시작)."""

    def __init__(self, n=5, gate=0.3, k=3):
        self.n, self.gate, self.k = n, gate, k
        self.buf, self.rej = [], 0
        self.t = 0.0             # 마지막으로 받아들인 시각

    def push(self, d, t=0.0):
        if len(self.buf) >= 3:
            med = sorted(self.buf)[len(self.buf) // 2]
            if abs(d - med) > self.gate:
                self.rej += 1
                if self.rej < self.k:
                    return False
                self.buf = []
        self.rej = 0
        self.t = t
        self.buf.append(d)
        del self.buf[:-self.n]
        return True

    def value(self):
        return sorted(self.buf)[len(self.buf) // 2] if self.buf else None


def _gn(P, d, x0, iters=12):
    """가우스-뉴턴. P: (n, k) 앵커, d: (n,) 거리, x0: (k,). → (x, 잔차)."""
    x = np.array(x0, dtype=float)
    for _ in range(iters):
        diff = x - P
        r = np.linalg.norm(diff, axis=1)
        r = np.maximum(r, 1e-6)
        J = diff / r[:, None]
        e = r - d
        try:
            dx = np.linalg.lstsq(J, -e, rcond=None)[0]
        except np.linalg.LinAlgError:
            break
        x += dx
        if np.linalg.norm(dx) < 1e-5:
            break
    res = np.linalg.norm(x - P, axis=1) - d
    return x, res


class Solver:
    def __init__(self, cfg, dz=-1.0, n=5, gate=0.3, out_gate_m=0.25, hold_sec=1.0):
        self.cfg = dict(cfg)
        self.dz_fixed = float(dz)
        self.n, self.gate = n, gate
        self.out_gate = out_gate_m
        # [실측 2026-12-20] 먼 앵커(27CC)는 DIST 줄 10개 중 1개꼴로만 실려 왔다. 그 줄만 기다리면
        #   거의 못 푼다 — 마지막 거리를 hold_sec 동안 쓴다. 장비가 0.08 m/s 라 1초면 8 cm 이내.
        self.hold = hold_sec
        self.filt = {}
        self.zs = []
        self.last = None
        self.n_rej = 0

    def set_cfg(self, cfg=None, dz=None):
        if cfg is not None:
            self.cfg = dict(cfg)
            self.last = None
            # 높이차 자동 추정을 새로 시작 — 예전 배치에서 모은 |z| 가 섞이면 안 된다 (2026-12-20)
            self.zs = []
        if dz is not None:
            self.dz_fixed = float(dz)

    def dz(self):
        if self.dz_fixed >= 0:
            return self.dz_fixed
        if len(self.zs) >= 10:
            return float(np.median(self.zs))
        return None

    def update(self, ranges, now=None):
        """ranges: {주소: 거리 m}. → dict(x, y, res_m, used, dropped, dz, z3d) 또는 None."""
        import time as _t
        now = _t.time() if now is None else now
        for a, d in ranges.items():
            f = self.filt.get(a)
            if f is None:
                f = self.filt[a] = RangeFilter(self.n, self.gate)
            if not f.push(d, now):
                self.n_rej += 1
        use = [(a, self.cfg[a], f.value()) for a, f in self.filt.items()
               if a in self.cfg and f.value() is not None and now - f.t <= self.hold]
        if len(use) < 3:
            return None
        P = np.array([u[1] for u in use], dtype=float)
        D = np.array([u[2] for u in use], dtype=float)
        # 높이차 자동 추정 — 3D 로 풀어 |z| 를 모은다 (앵커가 한 평면이면 부호는 모른다)
        z3 = None
        if self.dz_fixed < 0:
            c = P[:, :2].mean(0) if self.last is None else self.last
            x3, r3 = _gn(P, D, [c[0], c[1], P[:, 2].mean() + 1.0])
            if np.all(np.isfinite(x3)) and float(np.sqrt(np.mean(r3 ** 2))) < 0.15:
                z3 = abs(float(x3[2] - P[:, 2].mean()))
                if z3 < 3.0:
                    self.zs.append(z3)
                    del self.zs[:-300]
        dz = self.dz()
        dz = 0.0 if dz is None else dz
        # 수평거리로 바꿔 2D 로 푼다. 앵커 높이가 서로 달라도 각자 뺀다
        tag_z = P[:, 2].mean() + dz
        h = np.sqrt(np.maximum(D ** 2 - (tag_z - P[:, 2]) ** 2, 1e-4))
        P2 = P[:, :2]
        x0 = P2.mean(0) if self.last is None else self.last
        x, res = _gn(P2, h, x0)
        dropped = None
        if len(use) >= 4 and np.max(np.abs(res)) > self.out_gate:
            k = int(np.argmax(np.abs(res)))
            keep = [i for i in range(len(use)) if i != k]
            x2, res2 = _gn(P2[keep], h[keep], x)
            if np.max(np.abs(res2)) < np.max(np.abs(res)):
                x, res, dropped = x2, res2, use[k][0]
        if not np.all(np.isfinite(x)):
            return None
        self.last = x.copy()
        return {'x': float(x[0]), 'y': float(x[1]),
                'res_m': round(float(np.sqrt(np.mean(res ** 2))), 3),
                'used': [u[0] for u in use if u[0] != dropped], 'dropped': dropped,
                'dz': round(float(dz), 3), 'z3d': None if z3 is None else round(z3, 3)}


def anchors_from_3_distances(d_ox, d_oy, d_xy):
    """줄자 세 개(원점→X, 원점→Y, X→Y, m) → 원점 (0,0), X (d_ox,0), Y (x,y>0)."""
    if d_ox <= 0:
        raise ValueError('원점→X 거리가 0 이하')
    yx = (d_ox ** 2 + d_oy ** 2 - d_xy ** 2) / (2 * d_ox)
    yy2 = d_oy ** 2 - yx ** 2
    if yy2 <= 0:
        raise ValueError('세 거리로 삼각형이 안 된다 (값 확인)')
    return (0.0, 0.0), (d_ox, 0.0), (yx, math.sqrt(yy2))
