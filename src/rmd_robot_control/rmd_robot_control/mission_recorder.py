#!/usr/bin/env python3
"""L6 — 미션·결속 한 판을 **나중에 분석할 수 있는 형태로** 남긴다.

    /mission/status · /plan/status  ─▶  판 시작·끝 판정
    /rebar/grid_info 가 새로 오면   ─▶  그 코너의 영상·깊이·평면모델 스냅샷
    모든 상태 토픽                  ─▶  events.jsonl (시각 붙은 변화 기록)
    판이 끝나면                     ─▶  mission.json (점별 결과 요약)

## 왜 필요한가

2026-12-02 에 'ㅁ' 한 바퀴(결속 13점)를 돌고 나서 **디스크에 남은 것이
아무것도 없었다.** `detect_debug.png` 는 검출마다 덮어써서 마지막 것만
남았고, 교차점 좌표·목표·도달·성공 여부는 토픽으로 흘러가 사라졌다.
저널에서 사후에 긁어냈지만 그것도 보관 기간이 지나면 없어진다.

**특히 설정이 문제다.** 그날 하루에만 캘리 `b` 를 다섯 번 바꿨다. 기록에
설정이 없으면 "이 결과가 어느 캘리의 것이었나" 를 나중에 가릴 수 없다 —
`recal_collect` 가 장면마다 config 를 뜨지 않았다면 그날 분석이 통째로
불가능했을 자리가 실제로 있었다. 그래서 **판마다 설정을 통째로 뜬다.**

## 로스백과의 분담 (사용자 결정 2026-12-02)

로스백은 **나중에 UI 버튼으로** 사용자가 원할 때만 남긴다 — 시연은 하루 종일
반복하므로 전부 백으로 뜨는 것은 낭비고, 현장 데이터만 선택적으로 받으면 된다.
여기서는 로스백이 **못 하는 것**만 한다:
  · 설정 스냅샷 (백에는 안 들어간다)
  · 코너마다 **한 장씩만** 뜨는 영상·깊이 (연속 녹화는 컬러 1프레임 3.07MB,
    깊이 2.05MB 라 5분에 GB 단위가 된다)
  · 점 단위로 묶은 결과 (백은 토픽별로 흩어져 있다)

## 설계 규칙

⚠ **기록이 작업을 방해하면 안 된다.** 모든 저장은 try/except 로 감싸고,
  실패해도 미션은 그대로 간다. 다만 **조용히 넘기지 않는다** — 이 저장소는
  조용한 except 로 여러 번 시간을 잃었다 (오늘만 해도 `io` 임포트 누락으로
  모든 장면의 파라미터 기록이 비어 있었는데 아무도 몰랐다).

토픽  구독만 한다. **아무것도 발행하지 않는다** — 장비를 움직일 수 없다.
"""
import json
import os
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

BEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                  history=HistoryPolicy.KEEP_LAST)

# 판마다 통째로 뜰 설정 (저장소 루트 기준 상대경로)
CONFIG_FILES = (
    'data/calibration/stage_camera.yaml',
    'src/rebar_base_control/config/cameras.yaml',
    'src/rebar_base_control/config/tool_kinematics.yaml',
    'src/rebar_base_control/config/axes.yaml',
    'tools/motor/lateral_home.json',
)
# 런타임 값은 파일과 다를 수 있다 (`ros2 param set`). 실제 값을 뜬다.
PARAM_NODES = ('/crossing_detector', '/tying_planner', '/tying_sequence',
               '/stage_node', '/navigator')


def _root(start):
    """저장소 루트. `coverage_reach` 의 것을 그대로 쓴다 (자체 구현은 colcon
    사본에서 틀린 곳을 가리켰다 — 2026-11-28)."""
    try:
        from .coverage_reach import _find_root
        return _find_root(start)
    except Exception:
        d = os.path.abspath(start)
        while d != '/':
            if os.path.isdir(os.path.join(d, 'data', 'calibration')):
                return d
            d = os.path.dirname(d)
        return os.path.abspath(start)


def _jload(s):
    try:
        return json.loads(s) if s else None
    except ValueError:
        return None


class MissionRecorder(Node):
    def __init__(self):
        super().__init__('mission_recorder')
        self.declare_parameter('enabled', True)
        self.declare_parameter('save_images', True)
        # '' = <저장소>/data/missions
        self.declare_parameter('out_root', '')
        # 판이 끝난 뒤 이만큼은 더 받아 적는다 (복귀·주차가 뒤에 온다)
        self.declare_parameter('tail_sec', 20.0)
        # grid_info 가 이만큼 멎으면 "검출 묶음이 끝났다" 로 본다
        self.declare_parameter('gi_quiet_sec', 2.5)
        # ⚠ [2026-12-03] **결속 후 사진.** 한 자리 결속이 끝나 검출 자세로 돌아오면
        #   (`/plan/status` → done) 같은 코너 폴더에 `after.png` 를 한 장 더 뜬다.
        #   검출 전 `color.png` 와 같은 자세라 그대로 겹쳐 비교된다 — 태블릿 리포트의
        #   "결속 전/후" 와 나중의 결속 성공 자동 판정에 쓴다. 기본 꺼짐.
        self.declare_parameter('save_after', False)
        # 복귀 직후는 스테이지가 막 멈춘 참이라 한 박자 기다린다
        self.declare_parameter('after_delay_sec', 1.5)
        # ⚠ [2026-12-03] **언제 찍나.** 'done' = 복귀 끝(옛 동작). 'park' = 마지막 점을 끝내고
        #   복귀를 **시작하는 순간**. navigator 가 복귀 중에 주행을 겹쳐 시작하므로(drive_overlap)
        #   'done' 에서는 이미 다음 자리로 가는 중이었다 — 13:33 미션에서 1번 자리 사진이 주행
        #   300 중 256mm 간 뒤에 찍혀 2번 자리 '결속 전' 과 같은 장면이 됐다.
        #   'park' 는 건이 마지막 점 위에 있어 화면 일부를 가릴 수 있지만 **장소는 맞다.**
        #   찍는 순간 주행 중이면 after_meta 에 stale=true 로 남긴다.
        self.declare_parameter('after_on', 'done')

        self.root = _root(os.path.dirname(os.path.abspath(__file__)))
        self.gi_quiet = float(self.get_parameter('gi_quiet_sec').value)
        self.out_root = (str(self.get_parameter('out_root').value or '')
                         or os.path.join(self.root, 'data', 'missions'))

        self.S = {}                  # 마지막 상태 (토픽별)
        self.sess = None             # 지금 판의 폴더. None = 쉬는 중
        self.owner = None            # 'mission' | 'plan' — 누가 판을 열었나
        self.corner = 0
        self.ev = None               # events.jsonl 파일 객체
        self.gi_seen = 0             # grid_info 수신 수 (코너 트리거)
        self.gi_dumped = 0
        self.gi_t = 0.0              # 마지막 grid_info 시각
        self.t_end = None
        self._lock = threading.Lock()
        self._last = {}              # 변화 감지용
        self._plan_ph = None         # 직전 plan phase (after 트리거)
        self._after_at = None        # 이 시각이 지나면 after 를 뜬다
        # after 는 1Hz _tick 로는 늦다 (주행이 곧 시작된다) — 0.1s 로 따로 본다
        self.create_timer(0.1, self._after_tick)

        self.create_subscription(String, '/mission/status',
                                 lambda m: self._on('mission', m), 10)
        self.create_subscription(String, '/plan/status',
                                 lambda m: self._on('plan', m), 10)
        for t, k in (('/tying/status', 'tying'), ('/stage/status', 'stage'),
                     ('/drive/status', 'drive'), ('/lateral/state', 'lateral'),
                     ('/rebar/detector_status', 'detector'),
                     ('/homing_status', 'homing')):
            self.create_subscription(String, t,
                                     lambda m, k=k: self._on(k, m), 10)
        self.create_subscription(String, '/rebar/grid_info', self._on_gi, 10)
        self.create_subscription(Image, '/camera/color/image_raw',
                                 self._on_color, BEST)
        self.create_subscription(Image, '/camera/depth/image_raw',
                                 self._on_depth, BEST)
        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 lambda m: self.S.__setitem__('kc', _intr(m)), 10)
        self.create_timer(1.0, self._tick)
        self.get_logger().info(
            f'미션 기록기 시작 — 저장 위치 {self.out_root} '
            f'(구독만 한다. 발행 없음)')

    # ── 수신 ────────────────────────────────────────────────────────────
    def _on_color(self, m):
        self.S['color'] = m

    def _on_depth(self, m):
        self.S['depth'] = m

    def _on(self, key, msg):
        d = _jload(msg.data)
        if d is None:
            return
        self.S[key] = d
        if key == 'mission':
            self._lifecycle('mission', d.get('phase'))
        elif key == 'plan':
            ph = d.get('phase')
            when = str(self.get_parameter('after_on').value or 'done')
            trig = ((when == 'park' and ph == 'park' and self._plan_ph == 'run')
                    or (when != 'park' and ph == 'done' and self._plan_ph in ('run', 'park')))
            if (trig and self.sess
                    and bool(self.get_parameter('save_after').value)):
                self._after_at = time.time() + float(
                    self.get_parameter('after_delay_sec').value)
            self._plan_ph = ph
            self._lifecycle('plan', ph)
        # 바뀐 것만 적는다 — 1Hz 로 같은 값을 쌓으면 파일만 커진다
        sig = json.dumps(d, sort_keys=True, ensure_ascii=False)
        if self.sess and self._last.get(key) != sig:
            self._last[key] = sig
            self._write({'t': time.time(), 'topic': key, 'data': d})

    def _on_gi(self, msg):
        d = _jload(msg.data)
        if d is None:
            return
        self.S['grid_info'] = d
        self.gi_seen += 1
        self.gi_t = time.time()
        if self.sess:
            self._write({'t': time.time(), 'topic': 'grid_info', 'data': d})

    # ── 판 열고 닫기 ────────────────────────────────────────────────────
    def _lifecycle(self, who, phase):
        if not bool(self.get_parameter('enabled').value):
            return
        running = phase in ('run', 'ready', 'detect', 'planned', 'park')
        if running and self.sess is None:
            self._open(who)
        elif self.sess is not None and self.owner == who \
                and phase in ('done', 'failed', 'aborted', 'idle'):
            # 바로 닫지 않는다 — 복귀·주차 로그가 뒤에 온다
            if self.t_end is None:
                self.t_end = time.time()

    def _open(self, who):
        try:
            name = 'mission_' + time.strftime('%Y%m%d_%H%M%S')
            d = os.path.join(self.out_root, name)
            os.makedirs(d, exist_ok=True)
            self.sess, self.owner = d, who
            self.corner = 0
            self.gi_dumped = self.gi_seen
            self.t_end = None
            self._last = {}
            self.ev = open(os.path.join(d, 'events.jsonl'), 'a',
                           encoding='utf-8')
            self._snapshot_config(d)
            self.get_logger().warning(f'[기록 시작] {who} — {d}')
        except Exception as e:
            self.sess = self.ev = None
            self.get_logger().error(f'기록을 못 열었다 — {type(e).__name__}: {e}')

    def _close(self):
        d, self.sess = self.sess, None
        try:
            self._write_summary(d)
        except Exception as e:
            self.get_logger().error(f'요약을 못 썼다 — {type(e).__name__}: {e}')
        try:
            if self.ev:
                self.ev.close()
        except Exception:
            pass
        self.ev = None
        self.owner = None
        self.t_end = None
        self.get_logger().warning(f'[기록 끝] {d} — 코너 {self.corner}개')

    # ── 쓰기 ────────────────────────────────────────────────────────────
    def _write(self, obj):
        try:
            if self.ev:
                self.ev.write(json.dumps(obj, ensure_ascii=False) + '\n')
                self.ev.flush()
        except Exception as e:
            self.get_logger().warning(f'이벤트 기록 실패 — {e}')

    def _snapshot_config(self, d):
        """⚠⚠ **이게 이 노드의 존재 이유 중 절반이다.** 설정이 없으면 결과가
        어느 캘리의 것이었는지 나중에 못 가린다."""
        import shutil
        c = os.path.join(d, 'config')
        os.makedirs(c, exist_ok=True)
        for rel in CONFIG_FILES:
            src = os.path.join(self.root, rel)
            if os.path.isfile(src):
                try:
                    shutil.copy2(src, os.path.join(c, os.path.basename(src)))
                except Exception as e:
                    self.get_logger().warning(f'{rel} 복사 실패 — {e}')
            else:
                self.get_logger().warning(f'설정 파일 없음 — {rel}')
        for node in PARAM_NODES:
            try:
                out = subprocess.run(['ros2', 'param', 'dump', node],
                                     capture_output=True, text=True, timeout=25)
                if out.returncode == 0 and out.stdout.strip():
                    with open(os.path.join(
                            c, f"params{node.replace('/', '_')}.yaml"),
                            'w', encoding='utf-8') as f:
                        f.write(out.stdout)
                else:
                    self.get_logger().warning(
                        f'{node} 파라미터 덤프 실패 (rc={out.returncode})')
            except Exception as e:
                self.get_logger().warning(f'{node} 파라미터 덤프 못 씀 — {e}')
        try:
            g = subprocess.run(['git', '-C', self.root, 'rev-parse', 'HEAD'],
                               capture_output=True, text=True, timeout=10)
            s = subprocess.run(['git', '-C', self.root, 'status', '--porcelain'],
                               capture_output=True, text=True, timeout=10)
            with open(os.path.join(c, 'git.txt'), 'w', encoding='utf-8') as f:
                f.write(f'commit {g.stdout.strip()}\n\n변경된 작업트리:\n{s.stdout}')
        except Exception as e:
            self.get_logger().warning(f'깃 기록 못 씀 — {e}')

    def _dump_corner(self):
        """코너 하나의 영상·깊이·평면모델. 검출이 새로 돌았을 때만."""
        if not bool(self.get_parameter('save_images').value):
            return
        col, dep = self.S.get('color'), self.S.get('depth')
        if col is None or dep is None:
            self.get_logger().warning('코너 스냅샷 건너뜀 — 영상·깊이가 아직 없다')
            return
        import cv2
        self.corner += 1
        d = os.path.join(self.sess, f'corner_{self.corner:02d}')
        os.makedirs(d, exist_ok=True)
        a = np.frombuffer(col.data, np.uint8).reshape(col.height, col.width, -1)
        bgr = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if col.encoding == 'rgb8' else a
        cv2.imwrite(os.path.join(d, 'color.png'), bgr)
        cv2.imwrite(os.path.join(d, 'depth_u16.png'),
                    np.frombuffer(dep.data, np.uint16)
                    .reshape(dep.height, dep.width))
        json.dump({
            't': time.time(), 'captured': time.strftime('%Y-%m-%d %H:%M:%S'),
            'corner': self.corner,
            'color_intrinsics': self.S.get('kc'),
            'depth_encoding': 'uint16 PNG, 단위 mm, 0 = 없음',
            'grid_info': self.S.get('grid_info'),
            'stage': self.S.get('stage'), 'plan': self.S.get('plan'),
            'mission': self.S.get('mission'),
        }, open(os.path.join(d, 'meta.json'), 'w', encoding='utf-8'),
            ensure_ascii=False, indent=2)
        self.get_logger().info(f'[기록] 코너 {self.corner} 스냅샷 — {d}')

    def _after_tick(self):
        if self._after_at is None or time.time() < self._after_at or self.sess is None:
            return
        self._after_at = None
        with self._lock:
            try:
                self._dump_after()
            except Exception as e:
                self.get_logger().error(f'결속 후 사진 실패 — {type(e).__name__}: {e}')

    def _dump_after(self):
        """지금 코너 폴더에 결속 후 영상 한 장과 점별 결과."""
        col = self.S.get('color')
        if col is None or self.corner < 1:
            return self.get_logger().warning('결속 후 사진 건너뜀 — 영상이 없거나 코너 스냅샷 전')
        import cv2
        d = os.path.join(self.sess, f'corner_{self.corner:02d}')
        os.makedirs(d, exist_ok=True)
        a = np.frombuffer(col.data, np.uint8).reshape(col.height, col.width, -1)
        bgr = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if col.encoding == 'rgb8' else a
        cv2.imwrite(os.path.join(d, 'after.png'), bgr)
        pl = self.S.get('plan') or {}
        drv = self.S.get('drive') or {}
        stale = bool(drv.get('moving'))
        if stale:
            self.get_logger().warning(
                f'결속 후 사진을 찍는 순간 주행 중이었다 (moved {drv.get("moved_mm")}mm) — '
                f'장소가 다를 수 있다 (after_on={self.get_parameter("after_on").value})')
        json.dump({
            't': time.time(), 'captured': time.strftime('%Y-%m-%d %H:%M:%S'),
            'after_on': str(self.get_parameter('after_on').value),
            'stale': stale, 'drive': {'moving': drv.get('moving'), 'moved_mm': drv.get('moved_mm')},
            'plan_phase': pl.get('phase'),
            'corner': self.corner, 'points': pl.get('points'),
            'rejected': pl.get('rejected'), 'stage': self.S.get('stage'),
            'image_stamp': [col.header.stamp.sec, col.header.stamp.nanosec],
        }, open(os.path.join(d, 'after_meta.json'), 'w', encoding='utf-8'),
            ensure_ascii=False, indent=2)
        self.get_logger().info(f'[기록] 코너 {self.corner} 결속 후 사진 — {d}')

    def _write_summary(self, d):
        pl = self.S.get('plan') or {}
        ms = self.S.get('mission') or {}
        json.dump({
            'finished': time.strftime('%Y-%m-%d %H:%M:%S'),
            'owner': self.owner, 'corners': self.corner,
            'mission': {'phase': ms.get('phase'), 'detail': ms.get('detail'),
                        'steps': ms.get('steps')},
            'last_plan': {'phase': pl.get('phase'), 'detail': pl.get('detail'),
                          'points': pl.get('points')},
            'note': ('코너별 영상·깊이·설정은 corner_NN/ 과 config/ 에. '
                     '시각순 전체 변화는 events.jsonl 에.'),
        }, open(os.path.join(d, 'mission.json'), 'w', encoding='utf-8'),
            ensure_ascii=False, indent=2)

    # ── 주기 ────────────────────────────────────────────────────────────
    def _tick(self):
        if self.sess is None:
            return
        with self._lock:
            # ⚠ 평면 roll 중앙값 때문에 **한 코너에서 검출이 roll_samples(5)번**
            #   돈다. 올 때마다 뜨면 같은 자리를 다섯 장 찍는다. grid_info 가
            #   멎고 `gi_quiet_sec` 지난 뒤 **마지막 상태로 한 장만** 뜬다.
            if (self.gi_seen > self.gi_dumped
                    and time.time() - self.gi_t > self.gi_quiet):
                self.gi_dumped = self.gi_seen
                try:
                    self._dump_corner()
                except Exception as e:
                    # 기록 실패가 미션을 막으면 안 된다. 다만 조용히 넘기지 않는다.
                    self.get_logger().error(
                        f'코너 스냅샷 실패 — {type(e).__name__}: {e}')
            if self.t_end is not None and \
                    time.time() - self.t_end > float(
                        self.get_parameter('tail_sec').value):
                return self._close()


def _intr(m):
    return dict(fx=m.k[0], fy=m.k[4], cx=m.k[2], cy=m.k[5],
                w=m.width, h=m.height)


def main(args=None):
    rclpy.init(args=args)
    n = MissionRecorder()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.sess:
            n._close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
