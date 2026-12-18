#!/usr/bin/env python3
"""L5 — UWB(DWM1001) 실내측위 브릿지. 무버(태그)의 시리얼 셸을 읽어 토픽으로 낸다.

    DWM1001 태그 (USB-UART, 115200)  ─▶  `apg`·`la` 폴링  ─▶  /uwb/state · /uwb/pose

Marvelmind 와 **같은 자리에 꽂아 쓰는 대체 측위 수단**이다 (2026-12-18).
앵커는 원점(initiator)·X축·Y축 세 개이고 좌표는 앵커 자신에 저장돼 있다 —
태그는 `la` 로 그 좌표를, `apg` 로 자기 위치를 답한다.

## 셸에서 확인한 것 (2026-12-18, 펌웨어 x01030001)

- `\\r\\r` 로 셸에 들어간다. 이미 셸이면 프롬프트(`dwm> `)만 돌아온다.
- ⚠ **`quit` 을 보내지 않는다.** 나간 뒤에는 전원을 다시 넣기 전까지 셸이
  다시 안 열렸다 (앵커 두 개에서 재현).
- ⚠ **글자를 한꺼번에 보내면 빠진다.** `aps 527 4671 0` 이 `aps 52` 로
  들어갔다. 글자 사이 30ms 를 둔다.
- `apg` → `apg: x:1978 y:984 z:994 qf:51`  (mm, qf 0~100)
- `la`  → `0) id=0000000000003202 seat=0 seens=126 map=4000 pos=0.00:0.00:0.00`

## 믿을 수 있는 값만 넘긴다

- **`qf:0` 은 버린다.** 위치를 못 풀었을 때 나오는 값이다 (좌표는 직전 값이
  그대로 남아 있을 수 있다).
- 끊김은 `stale_sec` 동안 유효 좌표가 없는 것으로 본다. 묵은 좌표는 `ok:false`.
- ⚠ **Z 는 쓰지 않는다.** 앵커 세 개가 한 평면(z=0)이라 수직은 풀리지 않는다
  — 정지 상태에서 0.66~1.14m 로 흔들렸다.

## 튀는 값은 중앙값으로 거른다 (2026-12-18)

- 정지 상태에서 `lec` 로 앵커별 거리를 40초 받았다. **원점 앵커(3202) 거리만
  0.2~0.55m 길게 튄다** (400개 중 10개, sd 69mm — 나머지 둘은 sd 25mm, 튐 0~3개).
  가림·반사로 길게 재는 전형이다. 앵커가 셋뿐이라 하나가 틀리면 위치가 그대로 밀린다.
- 그래서 최근 `median_n` 개(기본 7 ≈ 1.4초)의 **축별 중앙값**을 낸다. 한두 샘플짜리
  튐은 사라진다. ⚠ 몇 초씩 이어지는 가림은 못 거른다 — 그건 설치(시야·넷째 앵커) 문제다.
- 원시값은 `tag_raw` 로 같이 낸다.

발행  /uwb/state  String(JSON)  {ok, age_s, rate_hz, qf, tag:{x,y,z}, anchors:[…], n_ok, n_dropped, port_ok, err}
      /uwb/pose   PointStamped  (x, y) m · UWB 좌표(원점 앵커 기준). **유효할 때만**
"""
import json
import re
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String

RE_APG = re.compile(r'apg:\s*x:(-?\d+)\s+y:(-?\d+)\s+z:(-?\d+)\s+qf:(\d+)')
# 줄 **전체**가 맞을 때만 받는다 — 글자가 빠져 두 줄이 붙으면 앞 앵커 주소에
# 뒤 앵커 좌표가 붙는다 (2026-12-18, 원점 앵커에 Y 앵커 좌표가 들어왔다).
RE_AN = re.compile(r'^\s*(?:\[[^\]]*\]\s*)?\d+\)\s+id=([0-9A-Fa-f]{16})\s+seat=\d+\s+seens=\d+\s+'
                   r'map=\S+\s+pos=(-?\d+\.\d\d):(-?\d+\.\d\d):(-?\d+\.\d\d)\s*$')
DEFAULT_PORT = ('/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_'
                'Bridge_Controller_0001-if00-port0')


class UwbBridge(Node):
    def __init__(self):
        super().__init__('uwb_bridge')
        dp = self.declare_parameter
        dp('port', DEFAULT_PORT)
        dp('baud', 115200)
        dp('poll_hz', 5.0)           # apg 를 묻는 주기. 태그 자체 갱신은 10Hz
        dp('anchors_every_sec', 5.0)  # la 를 묻는 주기
        dp('stale_sec', 1.0)         # 이만큼 유효 좌표가 없으면 끊김
        dp('char_gap_sec', 0.03)     # 글자 사이 간격 (모듈 문서 참고)
        dp('median_n', 7)            # 중앙값 창 (샘플 수). 1 이하면 거르지 않는다
        g = lambda k: self.get_parameter(k).value
        self.port = str(g('port'))
        self.baud = int(g('baud'))
        self.period = 1.0 / max(0.5, float(g('poll_hz')))
        self.an_every = float(g('anchors_every_sec'))
        self.stale = float(g('stale_sec'))
        self.gap = float(g('char_gap_sec'))
        self.med_n = max(1, int(g('median_n')))
        self.win = []                # 최근 유효 좌표 (t, x, y, z)
        self.raw = None

        self.lock = threading.Lock()
        self.tag = None              # (x, y, z) m
        self.qf = None
        self.t_ok = 0.0              # 마지막 유효 좌표 시각
        self.n_ok = 0
        self.n_bad = 0
        self.dt = []
        self.anchors = {}            # 주소 -> (x, y, z, 받은 시각)
        self.port_ok = False
        self.err = ''
        self._warned = False

        self.pub = self.create_publisher(PointStamped, '/uwb/pose', 10)
        self.pub_st = self.create_publisher(String, '/uwb/state', 10)
        self.create_timer(0.2, self._tick)
        self._run = True
        threading.Thread(target=self._io, daemon=True).start()
        self.get_logger().info(f'UWB 브릿지 시작 — {self.port} · apg {1/self.period:.0f}Hz')

    # ---- 시리얼 ----
    def _send(self, s, text):
        for ch in (text + '\r').encode():
            s.write(bytes([ch]))
            time.sleep(self.gap)

    @staticmethod
    def _read(s, sec, until=b'dwm> '):
        end = time.time() + sec
        buf = b''
        while time.time() < end:
            buf += s.read(4096)
            if until and buf.endswith(until):
                break
        return buf.decode(errors='replace')

    def _enter(self, s):
        for _ in range(3):
            s.write(b'\r')
            time.sleep(0.3)
            s.write(b'\r')
            if 'dwm>' in self._read(s, 1.5, until=None):
                return self._quiet(s)
        return False

    def _quiet(self, s):
        """거리 스트림(`lec`)이 켜져 있으면 끈다. `lec` 은 **토글**이고 전원을 다시
        넣기 전까지 남는다 — 켜진 채로는 `DIST,…` 줄이 `la`·`apg` 응답 사이에 끼어
        앵커 좌표가 뒤섞였다 (2026-12-18, 진단하느라 켠 것이 남아 있었다)."""
        for _ in range(3):
            if 'DIST,' not in self._read(s, 0.6, until=None):
                return True
            self.get_logger().warning('거리 스트림(lec)이 켜져 있다 — 끈다')
            self._send(s, 'lec')
            self._read(s, 0.5, until=None)
        return False

    def _io(self):
        import serial
        while self._run:
            try:
                with serial.Serial(self.port, self.baud, timeout=0.05) as s:
                    if not self._enter(s):
                        raise RuntimeError('셸이 안 열린다 (전원을 다시 넣어 볼 것)')
                    with self.lock:
                        self.port_ok, self.err = True, ''
                    self.get_logger().info('DWM1001 셸 연결')
                    t_an = 0.0
                    miss = 0
                    while self._run:
                        t0 = time.time()
                        if t0 - t_an >= self.an_every:
                            self._send(s, 'la')
                            self._on_la(self._read(s, 1.0))
                            t_an = time.time()
                        self._send(s, 'apg')
                        out = self._read(s, 0.6)
                        m = RE_APG.search(out)
                        if m:
                            miss = 0
                            self._on_apg(*[int(v) for v in m.groups()])
                        else:
                            miss += 1
                            if miss >= 10:
                                raise RuntimeError('apg 응답이 없다')
                        time.sleep(max(0.0, self.period - (time.time() - t0)))
            except Exception as e:        # 포트 없음·뽑힘·셸 실패 — 다시 시도한다
                with self.lock:
                    self.port_ok, self.err = False, str(e)[:200]
                time.sleep(2.0)

    def _on_apg(self, x, y, z, qf):
        now = time.time()
        with self.lock:
            self.qf = qf
            if qf <= 0:
                self.n_bad += 1
                return
            if self.t_ok:
                self.dt.append(now - self.t_ok)
                del self.dt[:-20]
            self.raw = (x / 1000.0, y / 1000.0, z / 1000.0)
            # 끊겼다 이어지면 묵은 샘플과 섞지 않는다
            self.win = [w for w in self.win if now - w[0] <= 3.0]
            self.win.append((now,) + self.raw)
            del self.win[:-self.med_n]
            med = lambda i: sorted(w[i] for w in self.win)[len(self.win) // 2]
            self.tag = (med(1), med(2), med(3))
            fx, fy = self.tag[0], self.tag[1]
            self.t_ok = now
            self.n_ok += 1
        p = PointStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = 'uwb'
        p.point.x, p.point.y, p.point.z = fx, fy, 0.0
        self.pub.publish(p)

    def _on_la(self, text):
        now = time.time()
        with self.lock:
            bad = []
            for ln in text.replace('\r', '\n').split('\n'):
                m = RE_AN.match(ln)
                if not m:
                    if 'id=' in ln or 'pos=' in ln:
                        bad.append(ln)
                    continue
                addr = m.group(1)[-4:].upper()
                self.anchors[addr] = (float(m.group(2)), float(m.group(3)),
                                      float(m.group(4)), now)
        if bad and now - getattr(self, '_t_badla', 0.0) > 30.0:
            self._t_badla = now
            self.get_logger().warning(f'la 응답이 깨졌다 — 버린 줄 {bad!r} · 전체 {text!r}')

    # ---- 발행 ----
    def _tick(self):
        now = time.time()
        with self.lock:
            age = (now - self.t_ok) if self.t_ok else None
            ok = age is not None and age <= self.stale
            rate = (len(self.dt) / sum(self.dt)) if len(self.dt) >= 2 and sum(self.dt) > 0 else None
            st = {
                'ok': bool(ok),
                'age_s': None if age is None else round(age, 2),
                'rate_hz': None if rate is None else round(rate, 1),
                'qf': self.qf,
                'tag': None if self.tag is None else
                       {'x': round(self.tag[0], 3), 'y': round(self.tag[1], 3),
                        'z': round(self.tag[2], 3)},
                'tag_raw': None if self.raw is None else
                           {'x': round(self.raw[0], 3), 'y': round(self.raw[1], 3)},
                'median_n': self.med_n,
                'anchors': [{'addr': a, 'x': v[0], 'y': v[1], 'z': v[2],
                             'age': round(now - v[3], 1)}
                            for a, v in sorted(self.anchors.items())],
                'n_ok': self.n_ok,
                'n_dropped': self.n_bad,
                'port_ok': self.port_ok,
                'err': self.err,
            }
        if not ok and self.t_ok and not self._warned:
            self.get_logger().warning(f'UWB 끊김 — 유효 좌표가 {age:.1f}초째 없다')
            self._warned = True
        elif ok and self._warned:
            self.get_logger().info('UWB 복구')
            self._warned = False
        self.pub_st.publish(String(data=json.dumps(st, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    n = UwbBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n._run = False
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
