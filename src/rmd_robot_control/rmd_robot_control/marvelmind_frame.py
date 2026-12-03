#!/usr/bin/env python3
"""L6 — Marvelmind 맵 좌표 ↔ 작업 좌표 변환. **ROS 무관 순수 모듈.**

    비컨이 주는 (x, y) [m, 맵 프레임] ─▶ (U, V) [mm, 작업 좌표]

## 무엇을 푸는가

Marvelmind 는 **고정 비컨으로 정의된 자기 맵 프레임**에서 좌표를 낸다. 원점과
축 방향은 맵을 freeze 할 때 정해지고, 현장에서 삼각대를 다시 세우면 바뀐다.
한편 `coverage_map`·`work_area` 는 **작업 좌표(정준 좌표계, 1번 자세 스테이지
mm)** 를 쓴다. 둘을 잇는 것은 평면 강체 변환 하나다:

    [U]   [cos θ  -sin θ] [x·1000]   [tx]
    [V] = [sin θ   cos θ] [y·1000] + [ty]

**스케일은 추정하지 않는다.** 둘 다 실제 길이(mm)이므로 축척은 1 이다. 3자유도
(θ, tx, ty)만 맞춘다 — 자유도를 늘리면 소수의 짝으로 과적합되고, 측정 잡음이
"축척이 0.98 이다" 같은 거짓 결론으로 흘러든다.

## 어떻게 맞추나

짝 `(맵 xy, 작업 UV)` 2개 이상으로 **닫힌 해**를 쓴다 (Umeyama/Kabsch 의 2D
회전 전용 형태) — 반복 최적화가 필요 없다:

    θ = atan2( Σ(a×b),  Σ(a·b) )      a = 맵 중심편차, b = 작업 중심편차
    t = 작업중심 − R·맵중심

⚠ **짝은 로봇을 움직여 만든다.** 같은 자리에서 두 번 찍으면 중심편차가 0 이라
  θ 가 정해지지 않는다 (`fit` 이 거부한다). 직선 주행 한 번 + 횡이동 한 번이면
  두 축으로 벌어진 짝이 생겨 가장 잘 정해진다.

⚠ 한 직선 위의 짝만 모으면 θ 는 나오지만 **그 직선에 수직한 방향의 오차를
  못 본다.** `fit` 이 짝의 퍼짐(span)을 같이 돌려주니 호출부가 판단할 것.

## ⚠ 좌우 반전 (2026-12-03 실장비 정렬 주행으로 확인)

거리만으로 만든 비컨 맵은 **거울상 모호성**이 있다 — Dashboard 가 고른 방향이 실제와
반대일 수 있다. 작업 좌표(x 전진, y 좌측)로 짧은 ㅁ 주행을 해서 맞춰 보니
반전 없음 잔차 236mm, **반전 47mm** 였다. 그래서 `reflect` 를 둔다:

    reflect = True 면  y → −y  를 먼저 하고 회전·이동

`fit(pairs, allow_reflect=True)` 이면 두 해를 다 풀어 잔차가 작은 쪽을 고른다.
기본값은 False (옛 동작) — 반전을 허용할지는 호출부가 정한다.

## 왜 비컨 좌표를 그대로 안 쓰나

`work_area` 의 울타리와 `coverage_map` 의 격자가 전부 작업 좌표에 있다. 측위
수단(비컨·코너 티칭·오도메트리)이 바뀌어도 그쪽은 안 바뀌어야 하므로, 변환을
여기 한 군데로 모은다.
"""
from __future__ import annotations

import math
import os
import time

M_TO_MM = 1000.0


def _root():
    """저장소 뿌리 — `work_area` 와 같은 규약 (검증된 쪽을 재사용한다)."""
    try:
        from .work_area import _root as r
    except ImportError:                  # 스크립트로 직접 돌릴 때
        from rmd_robot_control.work_area import _root as r
    return r()


def default_path():
    return os.path.join(_root(), 'data', 'marvelmind_frame.yaml')


class Frame:
    """맵 프레임(m) → 작업 좌표(mm) 평면 강체 변환."""

    def __init__(self, theta_deg=0.0, tx_mm=0.0, ty_mm=0.0, pairs=None,
                 rms_mm=None, span_mm=None, t=None, reflect=False, rms_other_mm=None):
        self.reflect = bool(reflect)      # 맵 y 를 뒤집고 나서 회전 (거울상 맵)
        self.rms_other_mm = rms_other_mm  # 다른 손잡이로 맞췄을 때 잔차 (판단 근거)
        self.theta = float(theta_deg)
        self.tx = float(tx_mm)
        self.ty = float(ty_mm)
        # 맞출 때 쓴 짝. "어디서 잰 변환인가" 를 되돌아볼 수 있어야 한다.
        self.pairs = [tuple(float(v) for v in p) for p in (pairs or [])]
        self.rms_mm = rms_mm
        self.span_mm = span_mm
        self.t = float(t if t is not None else time.time())

    # ---- 쓰기 ----
    def apply(self, x_m, y_m):
        """(x, y) [m, 맵] → (U, V) [mm, 작업 좌표]."""
        c = math.cos(math.radians(self.theta))
        s = math.sin(math.radians(self.theta))
        xm, ym = float(x_m) * M_TO_MM, float(y_m) * M_TO_MM
        if self.reflect:
            ym = -ym
        return (c * xm - s * ym + self.tx, s * xm + c * ym + self.ty)

    def inverse(self, u_mm, v_mm):
        """(U, V) [mm, 작업] → (x, y) [m, 맵]. 현장에서 영역을 맵 위에 그릴 때."""
        c = math.cos(math.radians(self.theta))
        s = math.sin(math.radians(self.theta))
        du, dv = float(u_mm) - self.tx, float(v_mm) - self.ty
        x, y = (c * du + s * dv) / M_TO_MM, (-s * du + c * dv) / M_TO_MM
        return (x, -y) if self.reflect else (x, y)

    def is_identity(self):
        return (not self.reflect and abs(self.theta) < 1e-9 and abs(self.tx) < 1e-9
                and abs(self.ty) < 1e-9)

    # ---- 맞추기 ----
    @classmethod
    def fit(cls, pairs, allow_reflect=False):
        """짝 `[(x_m, y_m, u_mm, v_mm), ...]` 2개 이상 → `Frame`.

        `allow_reflect` 면 맵 y 를 뒤집은 해도 풀어 잔차가 작은 쪽을 고른다
        (고른 쪽 `reflect`, 다른 쪽 잔차는 `rms_other_mm`)."""
        if allow_reflect:
            a = cls._fit1(pairs, False)
            b = cls._fit1(pairs, True)
            best, other = (a, b) if a.rms_mm <= b.rms_mm else (b, a)
            best.rms_other_mm = other.rms_mm
            return best
        return cls._fit1(pairs, False)

    @classmethod
    def _fit1(cls, pairs, reflect):
        """한 손잡이(반전 여부 고정)로 푼다.

        회전 전용 닫힌 해다. 반환 `Frame` 의 `rms_mm` 은 잔차, `span_mm` 은 맵
        쪽 짝이 퍼진 거리(최대 두 점 간)다 — **둘을 같이 봐야 한다.** 짝이
        몰려 있으면 잔차가 작아도 변환은 못 믿는다.
        """
        P0 = [tuple(float(v) for v in p) for p in pairs]
        P = [(p[0], -p[1], p[2], p[3]) for p in P0] if reflect else P0
        if len(P) < 2:
            raise ValueError(f'변환에는 짝 2개 이상이 필요하다 (지금 {len(P)})')
        n = len(P)
        mx = sum(p[0] for p in P) / n * M_TO_MM
        my = sum(p[1] for p in P) / n * M_TO_MM
        mu = sum(p[2] for p in P) / n
        mv = sum(p[3] for p in P) / n
        dot = cross = 0.0
        span = 0.0
        for i, p in enumerate(P):
            ax, ay = p[0] * M_TO_MM - mx, p[1] * M_TO_MM - my
            bu, bv = p[2] - mu, p[3] - mv
            dot += ax * bu + ay * bv
            cross += ax * bv - ay * bu
            for q in P[i + 1:]:
                span = max(span, math.hypot((p[0] - q[0]) * M_TO_MM,
                                            (p[1] - q[1]) * M_TO_MM))
        # ⚠ 같은 자리에서만 찍으면 dot·cross 가 둘 다 0 이라 θ 가 정의되지 않는다.
        #   atan2(0,0) 은 0 을 돌려주므로 조용히 "회전 없음" 이 된다 — 막는다.
        if math.hypot(dot, cross) < 1e-6:
            raise ValueError(
                '짝이 한 점에 몰려 있어 회전을 정할 수 없다 — '
                '로봇을 움직여 떨어진 자리에서 다시 찍을 것')
        theta = math.degrees(math.atan2(cross, dot))
        c, s = math.cos(math.radians(theta)), math.sin(math.radians(theta))
        tx = mu - (c * mx - s * my)
        ty = mv - (s * mx + c * my)
        f = cls(theta, tx, ty, pairs=P0, span_mm=span, reflect=reflect)
        err = [math.hypot(u - p[2], v - p[3])
               for p in P0 for u, v in [f.apply(p[0], p[1])]]
        f.rms_mm = math.sqrt(sum(e * e for e in err) / n)
        return f

    def warnings(self):
        """사람이 봐야 할 점. 거부하지 않고 알리기만 한다."""
        out = []
        if self.span_mm is not None and self.span_mm < 500.0:
            out.append(f'짝이 {self.span_mm:.0f}mm 안에만 있다 — '
                       f'회전각이 불안정하다 (1m 이상 벌릴 것)')
        if self.rms_mm is not None and self.rms_mm > 50.0:
            out.append(f'잔차 {self.rms_mm:.0f}mm — 비컨 ±20mm 보다 한참 크다. '
                       f'짝이 틀렸거나 삼각대가 움직였다')
        if len(self.pairs) == 2:
            out.append('짝이 2개뿐이라 잔차가 0 으로 나온다 — 검증이 안 된다. '
                       '3개 이상 모을 것')
        return out

    # ---- 저장 ----
    def to_dict(self):
        return {
            'theta_deg': round(self.theta, 4),
            'tx_mm': round(self.tx, 1),
            'ty_mm': round(self.ty, 1),
            'rms_mm': None if self.rms_mm is None else round(self.rms_mm, 2),
            'span_mm': None if self.span_mm is None else round(self.span_mm, 1),
            'reflect': self.reflect,
            'rms_other_mm': None if self.rms_other_mm is None else round(self.rms_other_mm, 2),
            'pairs': [[round(p[0], 4), round(p[1], 4),
                       round(p[2], 1), round(p[3], 1)] for p in self.pairs],
            'saved_at': time.strftime('%Y-%m-%d %H:%M:%S',
                                      time.localtime(self.t)),
        }

    @classmethod
    def from_dict(cls, d):
        return cls(d.get('theta_deg', 0.0), d.get('tx_mm', 0.0),
                   d.get('ty_mm', 0.0), pairs=d.get('pairs') or [],
                   rms_mm=d.get('rms_mm'), span_mm=d.get('span_mm'),
                   reflect=bool(d.get('reflect', False)), rms_other_mm=d.get('rms_other_mm'))

    def save(self, path=None):
        import yaml
        path = path or default_path()
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write('# Marvelmind 맵 좌표(m) → 작업 좌표(mm) 변환\n')
            f.write('#   (U, V) = R(theta) · (x, ±y) · 1000 + (tx, ty)   (reflect 면 y 부호 반전)\n')
            f.write('# ⚠ 맵을 다시 freeze 하거나 삼각대를 옮기면 **무효**다.\n')
            f.write('# ⚠ 작업 좌표는 호밍 원점 기준이다 — 재호밍하면 다시 맞출 것.\n')
            yaml.safe_dump(self.to_dict(), f, allow_unicode=True,
                           sort_keys=False)
        return path

    @classmethod
    def load(cls, path=None):
        import yaml
        path = path or default_path()
        if not os.path.isfile(path):
            return None
        return cls.from_dict(yaml.safe_load(open(path)) or {})

    def __repr__(self):
        r = '' if self.rms_mm is None else f', 잔차 {self.rms_mm:.1f}mm'
        sp = '' if self.span_mm is None else f', 퍼짐 {self.span_mm:.0f}mm'
        return (f'<맵→작업 {"반전 " if self.reflect else ""}θ {self.theta:+.2f}° '
                f't ({self.tx:+.0f}, {self.ty:+.0f})mm{r}{sp}, '
                f'짝 {len(self.pairs)}개>')


# ── 자가테스트 ────────────────────────────────────────────────────────
def _selftest():
    ok = True

    def check(name, got, want=True):
        nonlocal ok
        good = (got == want)
        ok = ok and good
        print(f'  {"OK  " if good else "FAIL"} {name}'
              + ('' if good else f'  (got {got!r}, want {want!r})'))

    def near(name, a, b, tol):
        check(f'{name} ({a:.4f} ≈ {b:.4f})', abs(a - b) <= tol)

    # 알려진 변환으로 짝을 만들어 되찾는지 — 역문제 검증
    truth = Frame(37.0, 1234.0, -567.0)
    maps = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.5), (0.0, 1.5), (1.0, 0.75)]
    pairs = [(x, y) + truth.apply(x, y) for x, y in maps]
    f = Frame.fit(pairs)
    print(f'  참값 {truth}')
    print(f'  적합 {f}')
    near('θ 복원', f.theta, 37.0, 1e-6)
    near('tx 복원', f.tx, 1234.0, 1e-3)
    near('ty 복원', f.ty, -567.0, 1e-3)
    near('잔차 0', f.rms_mm, 0.0, 1e-6)
    near('퍼짐 = 대각 2500mm', f.span_mm, math.hypot(2000, 1500), 1e-3)

    # 왕복
    u, v = f.apply(1.23, -0.45)
    x2, y2 = f.inverse(u, v)
    near('apply→inverse 왕복 x', x2, 1.23, 1e-9)
    near('apply→inverse 왕복 y', y2, -0.45, 1e-9)

    # m → mm 축척이 들어갔나 (1m 움직이면 1000mm)
    a = Frame().apply(0.0, 0.0)
    b = Frame().apply(1.0, 0.0)
    near('1m = 1000mm', b[0] - a[0], 1000.0, 1e-9)
    check('항등 변환 판정', Frame().is_identity())
    check('비항등 판정', truth.is_identity(), False)

    # 잡음이 있어도 참값 근처
    import random
    random.seed(3)
    noisy = [(x, y, u + random.gauss(0, 20), v + random.gauss(0, 20))
             for x, y, u, v in pairs]
    fn = Frame.fit(noisy)
    print(f'  잡음 20mm → {fn}')
    near('잡음에도 θ 근처', fn.theta, 37.0, 2.0)
    check('잔차가 잡음 수준', fn.rms_mm < 40.0)

    # 한 점에 몰린 짝은 거부
    try:
        Frame.fit([(1.0, 1.0, 10.0, 10.0), (1.0, 1.0, 10.0, 10.0)])
        check('한 점 짝 거부', False)
    except ValueError:
        check('한 점 짝 거부', True)
    try:
        Frame.fit([(0.0, 0.0, 0.0, 0.0)])
        check('짝 1개 거부', False)
    except ValueError:
        check('짝 1개 거부', True)

    # 경고
    tight = Frame.fit([(0.0, 0.0, 0.0, 0.0), (0.1, 0.0, 100.0, 0.0),
                       (0.0, 0.1, 0.0, 100.0)])
    check('좁은 퍼짐 경고', any('퍼짐' in w or '안에만' in w
                            for w in tight.warnings()))
    check('짝 2개 경고', any('2개' in w for w in Frame.fit(pairs[:2]).warnings()))

    # 좌우 반전된 맵 — allow_reflect 로 되찾고, 반전 없이 맞추면 잔차가 커야 한다
    mirror = Frame(-14.0, 300.0, 1600.0, reflect=True)
    mp = [(x, y) + mirror.apply(x, y) for x, y in maps]
    fr = Frame.fit(mp, allow_reflect=True)
    print(f'  반전 참값 {mirror}')
    print(f'  반전 적합 {fr}')
    check('반전 판정', fr.reflect, True)
    near('반전 θ 복원', fr.theta, -14.0, 1e-6)
    near('반전 잔차 0', fr.rms_mm, 0.0, 1e-6)
    check('반전 없이 풀면 잔차 큼', Frame.fit(mp).rms_mm > 100.0)
    xr, yr = fr.inverse(*fr.apply(0.7, -1.1))
    near('반전 왕복 x', xr, 0.7, 1e-9)
    near('반전 왕복 y', yr, -1.1, 1e-9)
    check('반전 저장 왕복', Frame.from_dict(fr.to_dict()).reflect, True)
    check('반전 아니면 기본 그대로', Frame.fit(pairs, allow_reflect=True).reflect, False)

    # 저장 왕복
    d = f.to_dict()
    g = Frame.from_dict(d)
    near('to_dict/from_dict θ', g.theta, f.theta, 1e-4)

    print('\n전부 통과' if ok else '\n★ 실패 있음')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(_selftest())
