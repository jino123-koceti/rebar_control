"""장비 grid_refine 형식(fm['Q'] = 상부근 점의 평면 좌표, 3칸 솎음)으로 돌아가는 후보정 v2 — 장비 이식용 (2026-12-02).
refine(fm, cam_xyz) 와 같은 입·출력. 차이: 두 철근 방향을 국소 PCA 로 다시 맞추고(가로근이 몇 도 비스듬), 반복 평균으로 중심선을 잡는다.
평면 위 위치만 바꾸고 데크 위 높이는 검출점 그대로 둔다 (장비 refine 과 같은 규약)."""
import math
import numpy as np


def refine_v2(fm, cam_xyz, r_local=55.0, half_bar=11.0, iters=4, max_move=25.0, min_pts=25, max_dev_deg=12.0):
    q0 = np.array([float(cam_xyz @ fm['e1']), float(cam_xyz @ fm['e2'])])
    L = fm['Q'][np.linalg.norm(fm['Q'] - q0, axis=1) < r_local] - q0
    if len(L) < min_pts:
        return None
    lines = []
    for base in (fm['angp'], fm['angp'] + 90.0):
        t = math.radians(base); dvec = np.array([math.cos(t), math.sin(t)]); off = np.zeros(2)
        for it in range(iters):
            nv = np.array([-dvec[1], dvec[0]])
            sel = np.abs((L - off) @ nv) < half_bar + (6.0 if it == 0 else 0.0)
            if sel.sum() < 8:
                return None
            S = L[sel]; c = S.mean(0)
            w, V = np.linalg.eigh(np.cov((S - c).T)); dn = V[:, 1]
            if dn @ dvec < 0:
                dn = -dn
            if math.degrees(math.acos(min(1.0, abs(float(dn @ dvec))))) < max_dev_deg:
                dvec = dn
            off = c - (c @ dvec) * dvec
        lines.append((dvec, off))
    (d1, o1), (d2, o2) = lines
    A = np.array([d1, -d2]).T
    if abs(np.linalg.det(A)) < 0.2:
        return None
    s, _ = np.linalg.solve(A, o2 - o1)
    q = o1 + s * d1
    if np.linalg.norm(q) > max_move:
        return None
    return cam_xyz + q[0] * fm['e1'] + q[1] * fm['e2']


def local_band_points(depth, K, fm, u, v, win_px=80):
    """검출 화소 (u,v) 주변 창에서 원해상도로 상부근 점을 다시 고른다 (ROI 와 무관 — ROI 는 평면 맞춤에만).
    반환: (Q[N,2] 평면 좌표, h[N] 데크 위 높이)"""
    fx, fy, cx, cy = K
    H, W = depth.shape
    u0, u1 = max(0, int(u) - win_px), min(W, int(u) + win_px + 1)
    v0, v1 = max(0, int(v) - win_px), min(H, int(v) + win_px + 1)
    d = np.asarray(depth[v0:v1, u0:u1], np.float32)
    vv, uu = np.nonzero((d > 200) & (d < 1100))
    z = d[vv, uu]; uu = uu + u0; vv = vv + v0
    P = np.stack([(uu - cx) * z / fx, (vv - cy) * z / fy, z], 1)
    h = P @ fm['n'] + fm['d0']
    b = fm.get('band', (135.0, 190.0))
    s = (h > b[0]) & (h < b[1])
    return np.stack([P[s] @ fm['e1'], P[s] @ fm['e2']], 1), h[s]


def refine_local(depth, K, fm, u, v, **kw):
    """장비 이식용 최종형: 화소 (u,v) → 광선 ∩ 상부근 윗면 평면에서 출발 → 주변 원해상도 상부근 점으로 v2 → 높이는 윗면.
    반환 (cam_xyz, 이동mm) 또는 (None, 사유)."""
    fx, fy, cx, cy = K
    n, d0 = fm['n'], fm['d0']
    Q, h = local_band_points(depth, K, fm, u, v)
    if len(Q) < 60:
        return None, f'점 부족 {len(Q)}'
    top = float(np.percentile(h, 80))
    ray = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    c0 = (top - d0) / float(n @ ray) * ray
    fm2 = dict(fm, Q=Q)
    r = refine_v2(fm2, c0, min_pts=60, half_bar=kw.get('half_bar', 11.0), max_move=kw.get('max_move', 25.0))
    if r is None:
        return None, '선 못 찾음/이동 과다'
    return r, float(np.linalg.norm(r - c0))
