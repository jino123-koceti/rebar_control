#!/usr/bin/env python3
"""L6 — 작업영역. **ROS 무관 순수 모듈.**

    사람이 로봇을 모서리로 몰고 가 찍은 포즈 ─▶ 사각 ─▶ 울타리

## 무엇을 푸는가

현장에서 "여기까지가 우리 구역" 이 도면으로 안 나오는 경우가 있다. 측량도
비컨도 없이 경계를 정하려면 **로봇 자신을 자로 쓰는 것**이 가장 확실하다 —
사람이 리모콘으로 네 모서리까지 몰고 가며 "여기는 가도 된다" 를 눈으로
확인하고, 그 **포즈를 그대로** 경계로 쓴다 (코너 티칭).

나중에 실내 GPS(Marvelmind) 가 붙으면 같은 사각을 절대 좌표로 지정할 수
있게 되지만, **경계를 지키는 로직은 이 모듈 그대로**다. 측위 수단이 바뀌어도
여기는 안 바뀐다 — 그래서 포즈를 받는 쪽과 분리해 두었다.

## 왜 새 판정 로직을 만들지 않나

`coverage_space.FreeSpace` 가 이미 "몸체 사각이 장애물 사각과 겹치나" 로 포즈
가능 여부를 답한다. 작업영역 **바깥**을 거대한 사각 4개로 등록하면 그게 곧
울타리이고, `occupiable`·`move_ok`·`path_to`·`route` 가 **전부 공짜로** 그것을
지킨다 — 기둥을 피하는 것과 같은 메커니즘이다. 플래너는 손대지 않는다.

## 두 층을 모두 막아야 한다

    FreeSpace 사각   "로봇 몸체가 여기 있을 수 있나"   ← 포즈
    set_edge        "저 너머는 볼 것도 없다"           ← 결속 셀

`coverage_map.set_edge` 의 주석이 같은 말을 한다 ("`block_beyond` 가 이미 본
셀을 막는다면, 이쪽은 아직 안 본 곳을 막는다 — 둘 다 필요하다"). 포즈만
막으면 플래너가 갈 수 없는 자리를 계속 후보로 내고, 셀만 막으면 몸체가
경계를 넘어간다.

## ⚠⚠ 몸체 반폭만큼 바깥으로 밀어야 한다

티칭한 포즈는 **몸체 중심**이다. 몸체는 거기서 사방으로 뻗는다
(`FreeSpace.body` = 길이 1160·폭 940 + 여유 60 → U ±640 · V ±530).
울타리를 티칭값에 딱 붙이면 네 모서리가 전부 "설 수 없는 자리" 가 되어
**작업영역이 U 로 1.28m · V 로 1.06m 줄어든다.** 그래서 `apply()` 는 울타리를
`u_hi + body_u1` 처럼 몸체 반폭만큼 바깥에 세운다.

## ⚠ `merge=False` 로 넣는다

`FreeSpace.add` 의 기본값은 `merge=True` 다(같은 장애물을 여러 번 보므로).
울타리 사각 4개는 **모서리 바깥에서 서로 겹치므로** 합쳐지면 하나의 거대한
사각이 되고 작업영역 내부까지 전부 막힌다 — 로봇이 아무 데도 못 선다.

좌표계는 `coverage_map` 과 같은 **작업 좌표(정준 좌표계, 1번 자세 스테이지
mm)** 다. U = 주행방향, V = 횡방향.
"""
from __future__ import annotations

import os
import time

# 울타리 사각에 붙이는 꼬리표. `apply()` 를 다시 불러도 쌓이지 않게
# 이 접두사로 옛 울타리를 찾아 치운다 (merge=False 라 그냥 append 된다).
FENCE_WHY = '작업영역'
# 울타리 사각의 크기. 작업영역보다 충분히 크면 된다 — 반평면을 흉내 낸다.
BIG = 1.0e6


def _root():
    """저장소 뿌리. **`coverage_reach._find_root` 를 그대로 쓴다.**

    ⚠⚠ [2026-11-30] 처음에는 여기에 따로 짰다가 틀렸다 — 조상에 `data/` 와
      `src/` 가 있는지만 봤더니 colcon 사본(`build/<pkg>/<pkg>/`)에서는 뿌리가
      조상에 **없어서** 폴백으로 모듈 디렉터리를 돌려주고, 티칭 결과가
      `build/.../data/work_area.yaml` 에 저장됐다. 레포에 안 남고 clean 빌드에
      날아간다 — 조용히 틀리는 쪽이라 더 나쁘다.
      `coverage_reach` 쪽은 각 조상의 `src/rebar_control/` 도 같이 보므로
      두 경우를 다 맞춘다. 같은 것을 두 번 짜지 않는다.
    """
    try:
        from .coverage_reach import _find_root
    except ImportError:                  # 스크립트로 직접 돌릴 때
        from rmd_robot_control.coverage_reach import _find_root
    return os.environ.get('REBAR_ROOT') or _find_root(
        os.path.dirname(os.path.abspath(__file__)))


def default_path():
    return os.path.join(_root(), 'data', 'work_area.yaml')


def release(cmap):
    """지도에서 작업영역 흔적을 **전부** 걷어낸다. 실제 장애물은 남긴다.

    ⚠⚠ 울타리 사각만 지우면 모자란다. `apply()` 의 `set_edge` 가
      `block_beyond` 을 타고 **셀을 BLOCKED 로 바꿔 놓기** 때문이다. 그걸
      안 되돌리면 영역을 바꿔 다시 티칭해도 **옛 영역에서 막힌 셀이 영구히
      막힌 채** 남는다 (해제 후 재티칭이 바로 그 경로다).

    셀 상태는 `PENDING` 으로 되돌린다 — `block_beyond` 이 `PENDING`/`UNKNOWN`
    만 건드리므로 원래 상태가 그것뿐이다.
    """
    # ⚠ 상대 import 와 절대 import 를 둘 다 받는다. 이 모듈은 ROS 패키지로도
    #   돌고 `python3 work_area.py` 자가테스트로도 도는데, 스크립트로 돌면
    #   패키지 문맥이 없어 상대 import 가 터진다.
    # ⚠ 상태 문자열('blocked')을 여기 적지 않는다 — 출처는 `coverage_map` 하나다.
    try:
        from .coverage_map import BLOCKED, PENDING
    except ImportError:
        from rmd_robot_control.coverage_map import BLOCKED, PENDING
    sp = cmap.space
    n_rect = len(sp.rects)
    sp.rects = [r for r in sp.rects if not str(r[4]).startswith(FENCE_WHY)]
    n_edge = 0
    for k in [k for k, v in cmap.edge.items() if v[1] == FENCE_WHY]:
        del cmap.edge[k]
        n_edge += 1
    n_cell = 0
    for c in cmap.cells.values():
        if c.state == BLOCKED and c.why == FENCE_WHY:
            c.state, c.why = PENDING, ''
            n_cell += 1
    return {'rects': n_rect - len(sp.rects), 'edges': n_edge, 'cells': n_cell}


class WorkArea:
    """작업 좌표에서의 허용 **포즈** 사각.

    `u_lo..u_hi` × `v_lo..v_hi` 는 **로봇 몸체 중심이 있어도 되는 범위**다.
    결속이 닿는 범위는 여기에 결속영역(`reach_bbox`)만큼 더 넓다 — `apply()`
    가 그 차이를 반영해 `set_edge` 를 건다.
    """

    def __init__(self, u_lo, u_hi, v_lo, v_hi, taught=None, t=None):
        self.u_lo, self.u_hi = (float(min(u_lo, u_hi)), float(max(u_lo, u_hi)))
        self.v_lo, self.v_hi = (float(min(v_lo, v_hi)), float(max(v_lo, v_hi)))
        # 티칭 원본 포즈. 되돌아보며 "어디서 찍었나" 를 알 수 있어야 한다.
        self.taught = [(float(a), float(b)) for a, b in (taught or [])]
        self.t = float(t if t is not None else time.time())

    # ---- 만들기 ----
    @classmethod
    def from_poses(cls, poses):
        """티칭한 포즈들의 min/max 로 사각을 만든다. 2점 이상 필요.

        네 모서리를 다 찍는 것이 정석이지만 **대각 2점으로도 된다** — 사각이
        축에 정렬돼 있으므로 min/max 만 쓰기 때문이다. 점이 더 많으면 더
        안전한 쪽(바깥을 덜 먹는 쪽)으로 모인다.
        """
        pts = [(float(a), float(b)) for a, b in poses]
        if len(pts) < 2:
            raise ValueError(f'작업영역에는 포즈 2점 이상이 필요하다 (지금 {len(pts)})')
        us = [p[0] for p in pts]
        vs = [p[1] for p in pts]
        return cls(min(us), max(us), min(vs), max(vs), taught=pts)

    # ---- 질의 ----
    def size(self):
        """(U 길이, V 길이) mm."""
        return (self.u_hi - self.u_lo, self.v_hi - self.v_lo)

    def contains_pose(self, ru, rv):
        return (self.u_lo <= ru <= self.u_hi) and (self.v_lo <= rv <= self.v_hi)

    def warnings(self):
        """사람이 봐야 할 의심스러운 점. 거부하지 않고 알리기만 한다."""
        out = []
        du, dv = self.size()
        if du < 1.0 and dv < 1.0:
            out.append('영역이 한 점이다 — 로봇이 움직일 수 없다')
        elif du < 1.0:
            out.append(f'U 폭이 0 이다 — 주행 없이 횡이동만 한다 (V {dv:.0f}mm)')
        elif dv < 1.0:
            out.append(f'V 폭이 0 이다 — 횡이동 없이 주행만 한다 (U {du:.0f}mm)')
        if 0 < du < 100.0:
            out.append(f'U 폭 {du:.0f}mm 는 주행 1보(650mm)보다 작다')
        if 0 < dv < 50.0:
            out.append(f'V 폭 {dv:.0f}mm 는 횡이동 1회전(50mm)보다 작다')
        return out

    # ---- 적용 ----
    def apply(self, cmap):
        """지도에 울타리를 세운다. **여러 번 불러도 된다** (옛 울타리를 치운다).

        ⚠ 실제 장애물(기둥 등)은 건드리지 않는다 — 꼬리표로만 구분한다.
        """
        sp = cmap.space
        bu0, bu1, bv0, bv1 = sp.body          # 포즈 기준 몸체 사각 (음수/양수)

        # 옛 흔적을 먼저 전부 걷어낸다 — 사각(append 라 쌓인다)·에지·BLOCKED 셀.
        release(cmap)

        # ⚠⚠ 몸체 반폭만큼 **바깥**으로. 모듈 문서의 그 함정이다.
        U0, U1 = self.u_lo + bu0, self.u_hi + bu1
        V0, V1 = self.v_lo + bv0, self.v_hi + bv1

        # ⚠ merge=False — 네 사각은 모서리 바깥에서 서로 겹친다.
        sp.add(U1, U1 + BIG, V0 - BIG, V1 + BIG,
               why=f'{FENCE_WHY} U+', merge=False)
        sp.add(U0 - BIG, U0, V0 - BIG, V1 + BIG,
               why=f'{FENCE_WHY} U-', merge=False)
        sp.add(U0 - BIG, U1 + BIG, V1, V1 + BIG,
               why=f'{FENCE_WHY} V+', merge=False)
        sp.add(U0 - BIG, U1 + BIG, V0 - BIG, V0,
               why=f'{FENCE_WHY} V-', merge=False)

        # 결속 셀 층. 포즈가 영역 안이면 결속이 닿는 범위는 결속영역만큼 더
        # 넓다 — 그 경계 **너머**를 못박는다. 이게 없으면 플래너가 영역 밖을
        # 계속 보러 가자고 한다 (`set_edge` 주석).
        rb = cmap.reach_bbox                   # (u0, u1, v0, v1)
        cmap.set_edge('u', +1, self.u_hi + rb[1], FENCE_WHY)
        cmap.set_edge('u', -1, self.u_lo + rb[0], FENCE_WHY)
        cmap.set_edge('v', +1, self.v_hi + rb[3], FENCE_WHY)
        cmap.set_edge('v', -1, self.v_lo + rb[2], FENCE_WHY)
        return self

    # ---- 저장 ----
    def to_dict(self):
        return {
            'u_lo': round(self.u_lo, 1), 'u_hi': round(self.u_hi, 1),
            'v_lo': round(self.v_lo, 1), 'v_hi': round(self.v_hi, 1),
            'taught': [[round(a, 1), round(b, 1)] for a, b in self.taught],
            'saved_at': time.strftime('%Y-%m-%d %H:%M:%S',
                                      time.localtime(self.t)),
        }

    @classmethod
    def from_dict(cls, d):
        return cls(d['u_lo'], d['u_hi'], d['v_lo'], d['v_hi'],
                   taught=[tuple(p) for p in (d.get('taught') or [])])

    def save(self, path=None):
        import yaml
        path = path or default_path()
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write('# 작업영역 — 코너 티칭 결과 (rmd_robot_control/work_area.py)\n')
            f.write('# 작업 좌표(정준 좌표계, 1번 자세 스테이지 mm). U 주행 · V 횡.\n')
            f.write('# ⚠ 이 값은 **호밍 원점 기준**이다. 재호밍하면 다시 티칭할 것.\n')
            yaml.safe_dump(self.to_dict(), f, allow_unicode=True,
                           sort_keys=False)
        return path

    @classmethod
    def load(cls, path=None):
        """파일이 없으면 None. 있으면 `WorkArea`."""
        import yaml
        path = path or default_path()
        if not os.path.isfile(path):
            return None
        d = yaml.safe_load(open(path)) or {}
        if not all(k in d for k in ('u_lo', 'u_hi', 'v_lo', 'v_hi')):
            raise ValueError(f'{path} 에 u_lo/u_hi/v_lo/v_hi 가 없다')
        return cls.from_dict(d)

    def __repr__(self):
        du, dv = self.size()
        return (f'<작업영역 U {self.u_lo:.0f}~{self.u_hi:.0f} '
                f'V {self.v_lo:.0f}~{self.v_hi:.0f} '
                f'({du:.0f}×{dv:.0f}mm, 티칭 {len(self.taught)}점)>')


# ── 자가테스트 ────────────────────────────────────────────────────────
# `python3 work_area.py` 로 **장비 없이** 돈다. 모듈을 ROS 와 분리한 이유다.
# ⚠ 가짜 지도가 아니라 **실제 `CoverageMap`** 을 쓴다 — `apply()` 가 건드리는
#   것이 세 층(사각·에지·셀)이라, 흉내 낸 객체로는 셀 복구를 못 본다.
def _selftest():
    import sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))
    from rmd_robot_control.coverage_map import (
        CoverageMap, Reach, BLOCKED, PENDING)

    ok = True

    def check(name, got, want=True):
        nonlocal ok
        good = (got == want)
        ok = ok and good
        print(f'  {"OK  " if good else "FAIL"} {name}'
              + ('' if good else f'  (got {got!r}, want {want!r})'))

    reach = Reach.from_files()

    def fresh():
        return CoverageMap(reach)

    # ── 사각 · 포즈 ───────────────────────────────────────────────────
    wa = WorkArea.from_poses([(0, 0), (4000, 0), (4000, 3000), (0, 3000)])
    print(f'  {wa}')
    check('크기 4000×3000', wa.size() == (4000.0, 3000.0))
    check('경고 없음', wa.warnings() == [])

    cm = fresh()
    rb = cm.reach_bbox
    print(f'  결속영역 bbox U {rb[0]:.0f}~{rb[1]:.0f} · V {rb[2]:.0f}~{rb[3]:.0f}')
    wa.apply(cm)
    bu0, bu1, bv0, bv1 = cm.space.body
    print(f'  몸체 사각  U {bu0:.0f}~{bu1:.0f} · V {bv0:.0f}~{bv1:.0f}')
    check('울타리 4개', len([r for r in cm.space.rects
                           if str(r[4]).startswith(FENCE_WHY)]) == 4)

    # ⚠ 핵심: 티칭한 네 모서리에 **설 수 있어야** 한다 (몸체 반폭 함정)
    for q in [(0, 0), (4000, 0), (4000, 3000), (0, 3000), (2000, 1500)]:
        check(f'모서리/중앙 {q} 에 설 수 있다', cm.occupiable(*q))
    for q in [(-1, 0), (4001, 0), (0, -1), (0, 3001), (-500, -500)]:
        check(f'바깥 {q} 는 막힌다', cm.occupiable(*q), False)

    check('안→안 이동 가능', cm.space.move_ok((0, 0), (4000, 3000)))
    check('밖으로 나가는 이동 거부',
          cm.space.move_ok((2000, 1500), (5000, 1500)), False)
    check('경로가 나온다', cm.space.path_to((0, 0), (4000, 3000), cm.cost)
          is not None)

    # ── 에지 (결속 셀 층) ─────────────────────────────────────────────
    check('u+ 에지 = u_hi + reach_u1',
          abs(cm.edge[('u', 1, FENCE_WHY)][0] - (4000 + rb[1])) < 1e-6)
    check('v- 에지 = v_lo + reach_v0',
          abs(cm.edge[('v', -1, FENCE_WHY)][0] - (0 + rb[2])) < 1e-6)
    check('에지 꼬리표', cm.edge[('u', 1, FENCE_WHY)][1] == FENCE_WHY)

    # ── 셀: 영역 밖 관측은 BLOCKED, release 로 복구 ───────────────────
    cm2 = fresh()
    cm2.ru, cm2.rv = 0.0, 0.0
    cm2.observe([(0, 0), (200, 0), (-200, 0), (0, 200), (0, -200)])
    n_cells = len(cm2.cells)
    check('셀이 생겼다', n_cells > 0)
    # 아주 좁은 영역 → 결속영역을 더해도 일부 셀은 바깥이다
    WorkArea(0, 0, 0, 0).apply(cm2)
    blocked = [c for c in cm2.cells.values()
               if c.state == BLOCKED and c.why == FENCE_WHY]
    check('영역 밖 셀이 BLOCKED 됐다', len(blocked) > 0)
    info = release(cm2)
    print(f'  release → {info}')
    check('release 가 셀을 복구했다', info['cells'] == len(blocked))
    check('복구 뒤 울타리 셀 없음',
          [c for c in cm2.cells.values() if c.why == FENCE_WHY] == [])
    check('복구 뒤 상태는 PENDING',
          all(c.state == PENDING for c in blocked))
    check('복구 뒤 울타리 사각 없음',
          [r for r in cm2.space.rects
           if str(r[4]).startswith(FENCE_WHY)] == [])
    check('복구 뒤 에지 없음',
          [k for k, v in cm2.edge.items() if v[1] == FENCE_WHY] == [])

    # ── 재적용이 쌓이지 않는다 + 실제 장애물은 살아남는다 ─────────────
    cm3 = fresh()
    cm3.space.add(1000, 1200, 1000, 1200, why='기둥')
    for _ in range(3):
        wa.apply(cm3)
    check('재적용해도 울타리 4개', len([r for r in cm3.space.rects
                                 if str(r[4]).startswith(FENCE_WHY)]) == 4)
    check('기둥은 안 지워진다',
          any(str(r[4]) == '기둥' for r in cm3.space.rects))
    release(cm3)
    check('release 뒤에도 기둥은 남는다',
          any(str(r[4]) == '기둥' for r in cm3.space.rects))

    # ── 영역을 바꿔 티칭하면 옛 경계가 안 남는다 ──────────────────────
    cm4 = fresh()
    WorkArea(0, 1000, 0, 1000).apply(cm4)
    check('좁은 영역: (3000,0) 막힘', cm4.occupiable(3000, 0), False)
    WorkArea(0, 4000, 0, 1000).apply(cm4)
    check('넓힌 뒤: (3000,0) 열림', cm4.occupiable(3000, 0))

    # ── 만들기 · 저장 ─────────────────────────────────────────────────
    check('대각 2점 크기 2000×1000',
          WorkArea.from_poses([(500, 200), (2500, 1200)]).size()
          == (2000.0, 1000.0))
    try:
        WorkArea.from_poses([(0, 0)])
        check('1점 거부', False)
    except ValueError:
        check('1점 거부', True)
    check('좁은 영역 경고', len(WorkArea(0, 30, 0, 20).warnings()) > 0)
    check('to_dict/from_dict 왕복',
          WorkArea.from_dict(wa.to_dict()).size() == wa.size())

    print('\n전부 통과' if ok else '\n★ 실패 있음')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(_selftest())
