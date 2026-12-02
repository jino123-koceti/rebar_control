#!/usr/bin/env python3
"""재캘리 짝 수집 — **장면을 통째로 남긴다** (아이작심 재현용).

    python3 tools/calib/recal_collect.py detect              # 검출 + 넘버링 그림 + 장면 덤프
    python3 tools/calib/recal_collect.py go 8 1              # 8번 점으로 (1번 자세, XY 만)
    python3 tools/calib/recal_collect.py mark                # 지금 위치를 정답으로 기록
    python3 tools/calib/recal_collect.py up                  # Z 상승
    python3 tools/calib/recal_collect.py list                # 모은 짝
    python3 tools/calib/recal_collect.py reach 8             # 8번이 어느 자세에서 닿나

## 왜 새로 만들었나

기존 `stage_camera_calib.py` 는 짝을 `cam[x,y,depth] · stage · snap · gun` 으로만
남긴다. 그걸로는 **나중에 "왜 틀렸나" 를 못 본다** — 2026-11-30 에 X 가 +14mm
치우친 원인을 찾느라 검출 중심·깊이·캘리 셋을 하나씩 기각해야 했는데, 그때
이미지와 깊이가 남아 있어서 가능했다 (우연히 떠 둔 것이었다).

그래서 짝마다 **컬러·깊이·검출 전체·프레임 모델·전 축 각도**를 남긴다.
`meta.json` + `color.png` + `depth_u16.png` 만으로 심에서 같은 장면을 세우고
같은 알고리즘을 돌려 **정답(`truth`)과 바로 대조**할 수 있다.

## ⚠ 검출 집합은 `detect` 에서 얼린다

검출은 런마다 조금씩 달라지고 **인덱스도 바뀐다.** 사람이 그림을 보며
"8번" 이라고 말하는 동안 번호가 바뀌면 엉뚱한 점으로 간다. 그래서 `detect`
한 번의 결과를 얼려 두고, 이후 `go`/`mark` 는 전부 그 집합을 쓴다.
다시 검출하려면 `detect` 를 또 부르면 되고, 그때 번호가 새로 매겨진다.

## ⚠ 움직임은 XY 뿐이고 건은 끈다

`go` 는 z 를 **싣지 않는다** — 그러면 `tying_sequence` 가 Z 단계를 건너뛴다.
Z 는 사람이 리모콘으로 내려 교차점에 맞춘다. 건은 `gun_enabled:=false` 로
끄고 시작한다 (끝나면 되돌릴 것).
"""
import argparse
import io
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'src', 'rmd_robot_control'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'src', 'rebar_vision'))

import cv2                                               # noqa: E402
import rclpy                                             # noqa: E402
from geometry_msgs.msg import Point                      # noqa: E402
from rclpy.node import Node                              # noqa: E402
from rclpy.qos import (HistoryPolicy, QoSProfile,        # noqa: E402
                       ReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, Image            # noqa: E402
from std_msgs.msg import Empty, Int32, String            # noqa: E402

from rebar_base_interfaces.msg import RebarGrid          # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', '..'))
OUT = os.path.join(ROOT, 'data', 'calibration',
                   f"recal_{time.strftime('%Y%m%d')}")
STATE = os.path.join(OUT, 'session.json')
BEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                  history=HistoryPolicy.KEEP_LAST)


def load_state():
    if os.path.isfile(STATE):
        return json.load(open(STATE, encoding='utf-8'))
    return dict(frozen=None, pairs=[], active=None, scene=None)


def save_state(s):
    os.makedirs(OUT, exist_ok=True)
    json.dump(s, open(STATE, 'w', encoding='utf-8'), ensure_ascii=False, indent=2)


def reach_model():
    from rmd_robot_control.coverage_reach import Reach
    return Reach.from_files()


# 평면 roll → Y 보정. **tying_planner 의 roll_* 파라미터와 같은 값이어야 한다.**
#   ⚠⚠ 이 스크립트는 예측을 **직접 계산해서** `/tying/goal` 로 보낸다 —
#     플래너를 거치지 않는다. 여기에 보정이 없으면 "스크립트는 보정 없이
#     보내고 운영은 보정해서 가는" 불일치가 생기고, 그렇게 모은 짝은 실제
#     장비 오차가 아니라 **그 불일치**를 재게 된다. 한쪽을 바꾸면 반드시 둘 다.
ROLL_COEF_MM_PER_DEG = -10.73
ROLL_REF_DEG = 1.578
ROLL_FIX_MAX_MM = 25.0


def roll_fix_y(gi):
    """grid_info(dict) → Y 보정 mm, 사유. 못 쓰면 (0.0, 사유)."""
    if not gi or not gi.get('ok') or 'normal_cam' not in gi:
        return 0.0, 'normal_cam 없음'
    n = np.asarray(gi['normal_cam'], float)
    nn = float(np.linalg.norm(n))
    if nn < 1e-6:
        return 0.0, 'normal_cam 이 영벡터'
    n = n / nn
    roll = math.degrees(math.atan2(n[0], -n[2]))
    fix = ROLL_COEF_MM_PER_DEG * (roll - ROLL_REF_DEG)
    if abs(fix) > ROLL_FIX_MAX_MM:
        return (math.copysign(ROLL_FIX_MAX_MM, fix),
                f'roll {roll:.2f}\u00b0 \u2192 상한 {ROLL_FIX_MAX_MM:.0f}mm 로 잘랐다 '
                f'(원값 {fix:+.1f}mm) — 평면 적합이 튀지 않았나')
    return fix, f'roll {roll:.2f}\u00b0 (기준 {ROLL_REF_DEG:.2f}\u00b0) \u2192 Y {fix:+.1f}mm'


def to_stage(r, pose, cam, yfix=0.0):
    A, b = r.ab[pose]
    s = np.asarray(A, float) @ np.asarray(cam, float) + np.asarray(b, float)
    if yfix:
        s = s.copy()
        s[1] += yfix
    return s


def poses_for(r, cam, yfix=0.0):
    """자세별 (스테이지, 도달가능, 경계여유). 여유가 큰 순으로."""
    out = []
    for p in sorted(r.ab):
        s = to_stage(r, p, cam, yfix)
        e = r.env.get(p) or r.env.get(str(p)) or {}
        try:
            m = min(s[0] - e['x'][0], e['x'][1] - s[0],
                    s[1] - e['y'][0], e['y'][1] - s[1])
        except Exception:
            m = -1e9
        out.append((float(m), p, s))
    return sorted(out, reverse=True)


class Tool(Node):
    def __init__(self):
        super().__init__('recal_collect')
        self.S = {}
        self.create_subscription(
            Image, '/camera/color/image_raw',
            lambda m: self.S.__setitem__('color', (m, _bgr(m))), BEST)
        self.create_subscription(
            Image, '/camera/depth/image_raw',
            lambda m: self.S.__setitem__(
                'depth', np.frombuffer(m.data, np.uint16)
                .reshape(m.height, m.width).copy()), BEST)
        self.create_subscription(
            CameraInfo, '/camera/color/camera_info',
            lambda m: self.S.__setitem__('kc', _intr(m)), 10)
        self.create_subscription(
            CameraInfo, '/camera/depth/camera_info',
            lambda m: self.S.__setitem__('kd', _intr(m)), 10)
        self.create_subscription(RebarGrid, '/rebar/crossings',
                                 lambda m: self.S.__setitem__('grid', m), 10)
        self.create_subscription(String, '/rebar/grid_info',
                                 lambda m: self.S.__setitem__('gi', m.data), 10)
        self.create_subscription(String, '/stage/status',
                                 lambda m: self.S.__setitem__('stage', m.data), 10)
        self.create_subscription(String, '/homing_status',
                                 lambda m: self.S.__setitem__('homing', m.data), 10)
        self.trig = self.create_publisher(Empty, '/rebar/detect', 10)
        self.goal = self.create_publisher(Point, '/tying/goal', 10)
        self.gpose = self.create_publisher(Int32, '/tying/goal_pose', 10)
        self.sgoal = self.create_publisher(Point, '/stage/goal', 10)

    def send(self, pub, msg, name, sec=5.0):
        """발행이 **버려지지 않게** 구독자 매칭을 기다리고, 보낸 뒤에도 돌린다.

        ⚠ 이것 없이 publish 하고 바로 프로세스를 끝내면 DDS 디스커버리가
          끝나기 전이라 메시지가 **조용히 사라진다.** 2026-12-02 에 `up`·`go`
          가 '전송 완료' 를 찍고도 장비가 안 움직인 원인이 이것이다. 레이스라
          가끔은 통과하므로 더 나쁘다 — 통과한 한 번을 보고 멀쩡하다고 믿는다.
        """
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)
        if pub.get_subscription_count() == 0:
            print(f'  \u2605 {name} 구독자가 없다 \u2014 노드가 떴나? '
                  f'보내도 사라지므로 보내지 않았다')
            return False
        pub.publish(msg)
        # 매칭된 뒤에도 전송이 실제로 나가도록 조금 더 돌린다
        t0 = time.time()
        while time.time() - t0 < 0.5:
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def wait(self, keys, sec=25.0):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(k in self.S for k in keys):
                return True
        return False


def _bgr(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a.copy()


def _intr(m):
    return dict(fx=m.k[0], fy=m.k[4], cx=m.k[2], cy=m.k[5],
                w=m.width, h=m.height)


def snapshot_config(scene_dir):
    """**장면을 해석하는 데 쓴 설정을 통째로 뜬다. 장면마다 새로.**

    ⚠ 전에는 세션(=날짜)당 한 번만 떴다. 그러면 같은 날 `stage_camera.yaml`
      의 b 를 고치고 계속 모았을 때 **스냅샷이 옛 b 를 들고 있어** 기록한
      `pred` 를 재현할 수 없다. 2026-12-02 에 b 재적합 직후 바로 걸릴
      자리였다. 설정 파일은 다 합쳐 몇 KB 라 장면마다 떠도 싸다.

    ⚠⚠ 이게 없으면 기록한 `pred` 를 나중에 재현할 수 없다 — `stage_camera.yaml`
      의 A·b 가 바뀌면 같은 검출에서 다른 예측이 나오는데, 그게 모델 탓인지
      설정이 바뀐 탓인지 가릴 수가 없다. 아이작심은 **설정까지 같아야** 비교가
      된다. 설정 파일은 작으니 세션마다 통째로 복사한다.
    """
    import shutil
    import subprocess
    d = os.path.join(scene_dir, 'config')
    if os.path.isdir(d):
        return d                                   # 같은 장면 재시도
    os.makedirs(d, exist_ok=True)
    for rel in ('data/calibration/stage_camera.yaml',
                'src/rebar_base_control/config/cameras.yaml',
                'src/rebar_base_control/config/tool_kinematics.yaml',
                'src/rebar_base_control/config/axes.yaml',
                'tools/motor/lateral_home.json'):
        src = os.path.join(ROOT, rel)
        if os.path.isfile(src):
            shutil.copy2(src, os.path.join(d, os.path.basename(src)))
    # 런타임 파라미터는 파일과 다를 수 있다 (`ros2 param set`). 실제 값을 뜬다.
    for node in ('/crossing_detector', '/tying_sequence', '/stage_node',
                 '/tying_planner'):
        try:
            out = subprocess.run(['ros2', 'param', 'dump', node],
                                 capture_output=True, text=True, timeout=25)
            if out.returncode == 0 and out.stdout.strip():
                io.open(os.path.join(d, f"params{node.replace('/', '_')}.yaml"),
                        'w', encoding='utf-8').write(out.stdout)
            else:
                print(f'  \u2605 {node} 파라미터 덤프 실패 '
                      f'(rc={out.returncode}) — 노드가 떴나')
        except Exception as e:
            # ⚠ 전에는 여기서 조용히 넘겼다. 그래서 `io` 임포트 누락으로
            #   **모든 장면의 파라미터·깃 기록이 통째로 비었는데 아무도 몰랐다**
            #   (2026-12-02). 스냅샷이 비는 것은 조용히 지나갈 일이 아니다.
            print(f'  \u2605 {node} 파라미터 덤프 못 씀 — {type(e).__name__}: {e}')
    try:
        git = subprocess.run(['git', '-C', ROOT, 'rev-parse', 'HEAD'],
                             capture_output=True, text=True, timeout=10)
        dirty = subprocess.run(['git', '-C', ROOT, 'status', '--porcelain'],
                               capture_output=True, text=True, timeout=10)
        io.open(os.path.join(d, 'git.txt'), 'w', encoding='utf-8').write(
            f"commit {git.stdout.strip()}\n\n변경된 작업트리:\n{dirty.stdout}")
    except Exception as e:
        print(f'  \u2605 깃 기록 못 씀 — {type(e).__name__}: {e}')
    return d


# ── 검출 표준 자세 ───────────────────────────────────────────────────
# ⚠⚠ **검출은 항상 같은 갠트리 상태에서 한다.** 카메라는 프레임에 붙어
#   있고 갠트리는 그 프레임 위를 움직인다 — 갠트리가 어디 있느냐로 프레임
#   처짐이 달라지면 카메라가 미세하게 움직이고, 그러면 같은 교차점이 다른
#   카메라 좌표로 읽힌다. 2026-12-02 에 장면1 은 X -0.4 · Y 174.8 · 자세1,
#   장면2 는 X 71.8 · Y 175.8 · 자세3 에서 떴다 — 그 차이가 두 장면 사이
#   오차에 섞여 들어가 **분리할 수 없게 됐다.** 섞이지 않게 고정한다.
#   (휨이 실제 원인인지는 아직 못 밝혔다. 원인과 무관하게 변수를 줄인다.)
DET_X, DET_Y, DET_POSE = 0.0, 175.0, 1
DET_TOL_MM = 8.0


def cmd_ready(t, st, args):
    """검출 표준 자세로 보낸다 (X·Y·자세). Z 는 건드리지 않는다."""
    if not t.send(t.gpose, Int32(data=DET_POSE), '/tying/goal_pose'):
        return 1
    if not t.send(t.goal, Point(x=DET_X, y=DET_Y, z=float('nan')),
                  '/tying/goal'):
        return 1
    print(f'  검출 표준 자세로 전송 — X {DET_X:.0f} · Y {DET_Y:.0f} · '
          f'{DET_POSE}번 자세 (Z 는 유지)')
    return 0


def _at_detect_pose(t):
    """표준 자세에 있나. (ok, 설명) 를 준다."""
    if not t.wait(('stage',), 15.0):
        return False, '/stage/status 를 못 받았다'
    sd = _jload(t.S['stage']) or {}
    cur = sd.get('current_mm') or {}
    pose = sd.get('pose')
    try:
        dx, dy = abs(float(cur['x']) - DET_X), abs(float(cur['y']) - DET_Y)
    except Exception:
        return False, f'현재 위치를 못 읽었다: {sd}'
    if pose != DET_POSE:
        return False, f'자세가 {pose} 다 (표준 {DET_POSE})'
    if dx > DET_TOL_MM or dy > DET_TOL_MM:
        return False, (f"X {cur['x']:.1f} · Y {cur['y']:.1f} "
                       f"(표준 {DET_X:.0f} · {DET_Y:.0f}, 벗어남 "
                       f"{max(dx, dy):.1f}mm)")
    return True, f"X {cur['x']:.1f} · Y {cur['y']:.1f} · 자세 {pose}"


# ── 명령 ─────────────────────────────────────────────────────────────
def cmd_detect(t, st, args):
    ok, why = _at_detect_pose(t)
    if not ok:
        print(f'  \u2605 검출 표준 자세가 아니다 — {why}')
        if not args.force:
            print('     `ready` 로 보내고 다시 `detect` 하라 '
                  '(정말 여기서 떠야 하면 --force)')
            return 1
        print('     --force — 그대로 뜬다. 다른 장면과 섞어 적합하지 말 것')
    else:
        print(f'  검출 자세 확인 — {why}')
    if not t.wait(('color', 'depth', 'kc', 'kd')):
        print('  ★ 영상/깊이 수신 실패'); return 1
    t.S.pop('grid', None); t.S.pop('gi', None)
    if not t.send(t.trig, Empty(), '/rebar/detect'):
        return 1
    if not t.wait(('grid',), 60.0):
        print('  ★ 검출 수신 실패'); return 1
    t.wait(('gi',), 3.0)
    g = t.S['grid']
    scene = f"scene_{time.strftime('%H%M%S')}"
    d = os.path.join(OUT, scene)
    os.makedirs(d, exist_ok=True)
    cv2.imwrite(f'{d}/color.png', t.S['color'][1])
    cv2.imwrite(f'{d}/depth_u16.png', t.S['depth'])

    cfg = snapshot_config(d)
    r = reach_model()
    yfix, yfix_why = roll_fix_y(_jload(t.S.get('gi')))
    print(f'  평면 roll 보정 — {yfix_why}')
    dets = []
    for i, x in enumerate(g.detections):
        cam = [float(x.x), float(x.y), float(x.z)]
        pr = poses_for(r, cam, yfix)
        dets.append(dict(
            idx=i, u=int(x.pixel_u), v=int(x.pixel_v),
            conf=round(float(x.confidence), 4),
            depth_mm=round(float(x.depth_mm), 1),
            cam=[round(v, 2) for v in cam],
            poses={str(p): dict(x=round(float(s[0]), 1), y=round(float(s[1]), 1),
                                z=round(float(s[2]), 1), margin=round(m, 1),
                                ok=bool(m > 0)) for m, p, s in pr}))
    meta = dict(
        scene=scene, captured=time.strftime('%Y-%m-%d %H:%M:%S'),
        color_intrinsics=t.S['kc'], depth_intrinsics=t.S['kd'],
        depth_encoding='uint16 PNG, 단위 mm, 0 = 없음',
        homing=_jload(t.S.get('homing')), stage_at_detect=_jload(t.S.get('stage')),
        grid_info=_jload(t.S.get('gi')), detections=dets,
        roll_fix_y_mm=round(yfix, 3), roll_fix_why=yfix_why,
        roll_fix_params=dict(coef_mm_per_deg=ROLL_COEF_MM_PER_DEG,
                             ref_deg=ROLL_REF_DEG,
                             max_mm=ROLL_FIX_MAX_MM),
        detect_pose_standard=bool(_at_detect_pose(t)[0]),
        detect_pose_spec=dict(x=DET_X, y=DET_Y, pose=DET_POSE,
                              tol_mm=DET_TOL_MM),
        config_snapshot=os.path.relpath(cfg, d),
        config_note='이 장면을 해석한 설정 사본. 재현은 반드시 이 사본으로.')
    json.dump(meta, open(f'{d}/meta.json', 'w', encoding='utf-8'),
              ensure_ascii=False, indent=2)

    # 넘버링 그림 — 사람이 이걸 보고 번호를 부른다
    im = t.S['color'][1].copy()
    H, W = im.shape[:2]
    cv2.rectangle(im, (0, 0), (W, 46), (0, 0, 0), -1)
    cv2.putText(im, f"{scene}   detections {len(dets)}   (numbers are FROZEN"
                    f" until next 'detect')", (12, 32),
                cv2.FONT_HERSHEY_SIMPLEX, 0.78, (255, 255, 255), 2)
    for e in dets:
        u, v = e['u'], e['v']
        ok = [p for p, q in e['poses'].items() if q['ok']]
        c = (0, 220, 255) if ok else (120, 120, 120)
        cv2.drawMarker(im, (u, v), c, cv2.MARKER_CROSS, 30, 3)
        cv2.circle(im, (u, v), 24, c, 2)
        for col, th in (((0, 0, 0), 6), (c, 2)):
            cv2.putText(im, str(e['idx']), (u - 44, v - 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.15, col, th)
        lab = ('자세 ' + ','.join(ok)) if ok else '닿지 않음'
        for col, th in (((0, 0, 0), 4), (c, 1)):
            cv2.putText(im, lab, (u + 28, v + 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, th)
    fig = f'{d}/numbered.png'
    cv2.imwrite(fig, im)

    st.update(frozen=dets, scene=scene, active=None)
    save_state(st)
    print(f'  장면 {scene} — 검출 {len(dets)}개')
    print(f'  그림 {fig}')
    print(f"\n  {'#':>2} {'px':>12} {'conf':>5} {'depth':>6}  닿는 자세 (여유mm)")
    for e in dets:
        ok = [f"{p}({q['margin']:.0f})" for p, q in e['poses'].items() if q['ok']]
        print(f"  {e['idx']:>2} {'('+str(e['u'])+','+str(e['v'])+')':>12} "
              f"{e['conf']:>5.2f} {e['depth_mm']:>6.0f}  "
              + (' '.join(ok) if ok else '— 없음'))
    return 0


def cmd_reach(t, st, args):
    e = _pick(st, args.n)
    if e is None:
        return 1
    print(f"  #{e['idx']} 픽셀({e['u']},{e['v']}) conf {e['conf']:.2f} "
          f"depth {e['depth_mm']:.0f}")
    for p, q in e['poses'].items():
        print(f"    {p}번  X {q['x']:8.1f}  Y {q['y']:8.1f}  Z {q['z']:8.1f}   "
              + (f"도달 가능 (여유 {q['margin']:.0f}mm)" if q['ok']
                 else f"범위 밖 ({q['margin']:.0f}mm)"))
    return 0


def cmd_go(t, st, args):
    e = _pick(st, args.n)
    if e is None:
        return 1
    p = str(args.pose)
    q = e['poses'].get(p)
    if q is None:
        print(f'  ★ 자세 {p} 없음'); return 1
    if not q['ok']:
        print(f"  ★ #{e['idx']} 는 {p}번 자세에서 범위 밖이다 ({q['margin']:.0f}mm). "
              f"`reach {e['idx']}` 로 닿는 자세를 보라")
        return 1
    print(f"  #{e['idx']} → {p}번 자세  X {q['x']:.1f}  Y {q['y']:.1f}  "
          f"(모델 예측 Z {q['z']:.1f}, z 는 싣지 않는다)")
    if not t.send(t.gpose, Int32(data=int(p)), '/tying/goal_pose'):
        return 1
    if not t.send(t.goal,
                  Point(x=float(q['x']), y=float(q['y']), z=float('nan')),
                  '/tying/goal'):
        return 1
    st['active'] = dict(idx=e['idx'], pose=int(p),
                        pred=[q['x'], q['y'], q['z']])
    save_state(st)
    print('  전송 완료 — 도착 후 리모콘으로 미세조정하고 `mark`')
    return 0


def cmd_mark(t, st, args):
    a = st.get('active')
    if a is None:
        print('  ★ 활성 점이 없다 — 먼저 `go <n> <pose>`'); return 1
    if not t.wait(('stage',), 15.0):
        print('  ★ /stage/status 수신 실패'); return 1
    sd = _jload(t.S['stage']) or {}
    cur = sd.get('current_mm') or {}
    if not all(k in cur for k in 'xyz'):
        print(f'  ★ 현재 위치를 못 읽었다: {sd}'); return 1
    truth = [round(float(cur['x']), 2), round(float(cur['y']), 2),
             round(float(cur['z']), 2)]
    err = [round(truth[i] - a['pred'][i], 2) for i in range(3)]
    pair = dict(scene=st['scene'], idx=a['idx'], pose=a['pose'],
                cam=_pick(st, a['idx'])['cam'],
                pred=a['pred'], truth=truth, err=err,
                stage_status=sd, t=time.strftime('%Y-%m-%d %H:%M:%S'))
    st['pairs'].append(pair)
    st['active'] = None
    save_state(st)
    json.dump(st['pairs'], open(os.path.join(OUT, 'pairs.json'), 'w',
                                encoding='utf-8'), ensure_ascii=False, indent=2)
    print(f"  짝 {len(st['pairs'])} 기록 — #{pair['idx']} {pair['pose']}번 자세")
    print(f"    예측 X {a['pred'][0]:8.1f}  Y {a['pred'][1]:8.1f}  Z {a['pred'][2]:8.1f}")
    print(f"    정답 X {truth[0]:8.1f}  Y {truth[1]:8.1f}  Z {truth[2]:8.1f}")
    print(f"    오차 X {err[0]:+8.1f}  Y {err[1]:+8.1f}  Z {err[2]:+8.1f}")
    return 0


def cmd_up(t, st, args):
    if not t.send(t.sgoal,
                  Point(x=float('nan'), y=float('nan'), z=float(args.z)),
                  '/stage/goal'):
        return 1
    print(f'  Z → {args.z:.0f}mm (x·y 유지)')
    return 0


def cmd_list(t, st, args):
    ps = st.get('pairs') or []
    if not ps:
        print('  모은 짝 없음'); return 0
    print(f"  {'#':>3} {'자세':>4} {'det':>4}  {'ΔX':>7} {'ΔY':>7} {'ΔZ':>7}   장면")
    for i, p in enumerate(ps, 1):
        print(f"  {i:>3} {p['pose']:>4} {p['idx']:>4}  "
              f"{p['err'][0]:>+7.1f} {p['err'][1]:>+7.1f} {p['err'][2]:>+7.1f}   {p['scene']}")
    for ax, nm in ((0, 'ΔX'), (1, 'ΔY'), (2, 'ΔZ')):
        v = [p['err'][ax] for p in ps]
        print(f"  {nm} 평균 {np.mean(v):+.1f}  표준편차 {np.std(v):.1f}  "
              f"범위 {min(v):+.1f}~{max(v):+.1f}")
    return 0


def _pick(st, n):
    fr = st.get('frozen')
    if not fr:
        print('  ★ 얼린 검출이 없다 — 먼저 `detect`'); return None
    for e in fr:
        if e['idx'] == n:
            return e
    print(f'  ★ #{n} 없음 (0~{len(fr)-1})'); return None


def _jload(s):
    try:
        return json.loads(s) if s else None
    except Exception:
        return None


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    dp = sub.add_parser('detect', help='검출 + 넘버링 그림 + 장면 덤프')
    dp.add_argument('--force', action='store_true',
                    help='표준 자세가 아니어도 뜬다 (권장하지 않음)')
    sub.add_parser('ready', help='검출 표준 자세로 이동')
    g = sub.add_parser('go', help='그 점으로 XY 이동 (z 안 실음)')
    g.add_argument('n', type=int); g.add_argument('pose', type=int)
    sub.add_parser('mark', help='지금 위치를 정답으로 기록')
    u = sub.add_parser('up', help='Z 상승')
    u.add_argument('--z', type=float, default=0.0)
    sub.add_parser('list', help='모은 짝')
    rr = sub.add_parser('reach', help='자세별 도달 가능 여부')
    rr.add_argument('n', type=int)
    a = ap.parse_args()
    rclpy.init()
    t = Tool()
    st = load_state()
    try:
        rc = dict(detect=cmd_detect, go=cmd_go, mark=cmd_mark, up=cmd_up,
                  list=cmd_list, reach=cmd_reach, ready=cmd_ready)[a.cmd](t, st, a)
    finally:
        t.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
