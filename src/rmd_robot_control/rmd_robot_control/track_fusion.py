"""비컨(UWB·Marvelmind) 궤적 + 엔코더(미션 단계) 융합 — 리포트 '작업 위치' 용. 2026-12-20

왜: UWB 는 정지 상태에서도 0.1~0.15 m 씩 튀고 순간 0.3~1.2 m 까지 뛴다
    (12/18·12/20 실측). 짧은 이동은 엔코더가 훨씬 정확하다 — 전진 200 mm 가
    UWB 로 127~309 mm, 횡 200 mm 가 36 mm 로 찍힌 구간도 있었다.
어떻게:
  1) 위치는 엔코더로 잇는다. 주행 = drive/status 의 moved_mm, 횡이동 = 회전수 × mm_per_turn
     (진행 구간 동안 선형). 모두 미션 events.jsonl 에서 읽는다 — 새 기록을 만들지 않는다.
  2) 결속 단계(장비 정지) 동안의 비컨 값 중앙값만 측정으로 쓴다. 주행 중 값은 버린다.
  3) 처음 4개 정지점으로 엔코더 좌표 → 비컨 좌표 회전·평행이동을 맞춘다 (반사는 없다고 본다).
  4) 엔코더 오프셋을 2축 칼만으로 보정: 엔코더 불확실도는 이동량에 비례(주행 2 %, 횡 5 %),
     측정 분산 = (흔들림 MAD)²/n + 80 mm² (12/20 고정 정렬 뒤 잔차 rms 87 mm).
     3σ 또는 250 mm 넘게 어긋나면 버린다.
  5) 보정량은 다음 이동 동안 서서히 반영 — 정지 중 위치가 움직이지 않는다.
  ⚠ 참값(줄자) 검증은 아직 없다. 엔코더 기준으로만 비교했다.
"""
import re

import numpy as np

RE_DRIVE = re.compile(r'^drive\s+(-?\d+(?:\.\d+)?)')
RE_LAT = re.compile(r'^lateral\s+([+-]?\d+)')


def _steps(events):
    """미션 단계 시간표 [(t0, t1, 'drive'|'lateral'|'tie'|..., 값)]."""
    out, cur, t_done = [], None, None
    for e in events:
        if e.get('topic') != 'mission':
            continue
        d = e.get('data') or {}
        if d.get('phase') == 'done' and t_done is None:
            t_done = e['t']
        i = d.get('current')
        st = d.get('steps') or []
        if i is None or i >= len(st):
            continue
        key = (i, d.get('laps'))
        if key != cur:
            cur = key
            s = str(st[i].get('step') or '')
            m1, m2 = RE_DRIVE.match(s), RE_LAT.match(s)
            kind, val = (('drive', float(m1.group(1))) if m1 else
                         ('lateral', int(m2.group(1))) if m2 else (s.split(' ')[0], None))
            out.append([e['t'], None, kind, val])
    for a, b in zip(out, out[1:]):
        a[1] = b[0]
    if out:
        out[-1][1] = t_done or out[-1][0] + 30.0
    return out


def _encoder(T, steps, drives, mm_per_turn):
    """시각 T 마다 엔코더 위치 (전진 mm, 횡 mm)."""
    dt = np.array([d[0] for d in drives]) if drives else np.zeros(0)
    E = np.zeros((len(T), 2))
    for k, t in enumerate(T):
        x = y = 0.0
        for t0, t1, kind, val in steps:
            if t0 > t:
                break
            if kind == 'drive':
                if t >= t1:
                    x += val
                else:
                    i = np.searchsorted(dt, t, side='right') - 1
                    mv = None
                    while i >= 0 and dt[i] >= t0:
                        if drives[i][1] is not None:
                            mv = drives[i][1]
                            break
                        i -= 1
                    x += 0.0 if mv is None else float(np.sign(val)) * abs(mv)
            elif kind == 'lateral':
                f = 1.0 if t >= t1 else (t - t0) / max(1e-3, t1 - t0)
                y += val * mm_per_turn * f
        E[k] = (x, y)
    return E


def _align(A, B):
    if len(A) < 2 or np.linalg.norm(A.max(0) - A.min(0)) < 150:
        return None
    Ac, Bc = A - A.mean(0), B - B.mean(0)
    u, s, vt = np.linalg.svd(Ac.T @ Bc)
    R = (u @ vt).T
    if np.linalg.det(R) < 0:
        vt[-1] *= -1
        R = (u @ vt).T
    return R, B.mean(0) - R @ A.mean(0)


def fuse_track(samples, events, mm_per_turn=50.0):
    """samples: [(t, x_m, y_m)] 비컨 궤적, events: 미션 events.jsonl (dict 목록).
    → {'pts': [[x_m, y_m]] (samples 와 같은 시각), 'stops': [...], 'rot_deg', 'n_used', 'n_drop'} 또는 None."""
    if len(samples) < 10:
        return None
    steps = _steps(events)
    if not any(s[2] in ('drive', 'lateral') for s in steps):
        return None
    drives = [(e['t'], (e.get('data') or {}).get('moved_mm')) for e in events
              if e.get('topic') == 'drive' and isinstance(e.get('data'), dict)]
    S = np.array(samples, dtype=float)
    S = S[np.argsort(S[:, 0])]
    T, U = S[:, 0], S[:, 1:3] * 1000.0
    E = _encoder(T, steps, drives, mm_per_turn)

    # 정지 구간 = 결속(=비이동) 단계. 시작 1초 뒤 ~ 끝 0.5초 전
    stops = []
    for t0, t1, kind, _ in steps:
        if kind in ('drive', 'lateral'):
            continue
        m = (T >= t0 + 1.0) & (T <= t1 - 0.5)
        if m.sum() < 3:
            continue
        u = U[m]
        med = np.median(u, 0)
        mad = np.median(np.abs(u - med), 0) * 1.4826
        k_end = int(np.where(m)[0][-1])
        stops.append({'t': float(t1), 'k': k_end, 'enc': E[k_end].copy(), 'uwb': med,
                      'mad': mad, 'n': int(m.sum())})
    if len(stops) < 3:
        return None

    off, P = np.zeros(2), np.eye(2) * 300.0 ** 2
    R = tr = None
    offh = np.zeros((len(T), 2))
    si, last_e = 0, E[0].copy()
    n_used = n_drop = 0
    for k in range(len(T)):
        de = np.abs(E[k] - last_e)
        last_e = E[k].copy()
        P += np.diag([(0.02 * de[0]) ** 2 + 1.0, (0.05 * de[1]) ** 2 + 1.0])
        while si < len(stops) and stops[si]['k'] == k:
            s = stops[si]
            si += 1
            if si <= 4:
                a = _align(np.array([q['enc'] + off for q in stops[:si]]),
                           np.array([q['uwb'] for q in stops[:si]]))
                if a:
                    R, tr = a
            if R is None:
                continue
            z = R.T @ (s['uwb'] - tr)
            innov = z - (s['enc'] + off)
            Rm = np.diag(np.maximum(s['mad'], 20.0) ** 2 / max(1.0, s['n'] / 2.0) + 80.0 ** 2)
            Sm = P + Rm
            md = float(innov @ np.linalg.inv(Sm) @ innov)
            s['innov_mm'] = [round(float(v)) for v in innov]
            if md < 9.21 and np.linalg.norm(innov) < 250.0:
                K = P @ np.linalg.inv(Sm)
                off = off + K @ innov
                P = (np.eye(2) - K) @ P
                s['used'] = True
                n_used += 1
            else:
                s['used'] = False
                n_drop += 1
        offh[k] = off
    if R is None:
        return None
    # 보정량은 업데이트 다음 이동 동안 선형으로 반영
    offs = np.repeat(offh[:1], len(T), 0)
    moving = np.zeros(len(T), bool)
    for t0, t1, kind, _ in steps:
        if kind in ('drive', 'lateral'):
            moving |= (T >= t0) & (T <= t1)
    ups = [k for k in range(1, len(T)) if np.any(offh[k] != offh[k - 1])]
    for u in ups:
        j = u
        while j < len(T) - 1 and not moving[j]:     # 이동 시작
            j += 1
        e = j
        while e < len(T) - 1 and moving[e]:          # 이동 끝
            e += 1
        prev = offs[u - 1].copy()
        for q in range(u, len(T)):
            f = 0.0 if q < j else 1.0 if e <= j else min(1.0, (q - j) / (e - j))
            offs[q] = prev + (offh[u] - prev) * f
    # 그리기는 전체 정지점으로 맞춘 좌표계 (리포트는 끝난 뒤 다시 그린다)
    Af = _align(np.array([s['enc'] for s in stops]), np.array([s['uwb'] for s in stops]))
    Rf, tf = Af if Af else (R, tr)
    F = (Rf @ (E + offs).T).T + tf
    return {
        'pts': [[round(float(p[0]) / 1000.0, 3), round(float(p[1]) / 1000.0, 3)] for p in F],
        'stops': [{'x': round(float(s['uwb'][0]) / 1000.0, 3), 'y': round(float(s['uwb'][1]) / 1000.0, 3),
                   'used': s.get('used'), 'innov_mm': s.get('innov_mm'),
                   'mad_mm': round(float(max(s['mad']))), 'n': s['n']} for s in stops],
        'rot_deg': round(float(np.degrees(np.arctan2(Rf[1, 0], Rf[0, 0]))), 1),
        'n_used': n_used, 'n_drop': n_drop, 'mm_per_turn': mm_per_turn,
    }
