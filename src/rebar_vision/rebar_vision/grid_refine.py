"""
RF-DETR 교차점의 **국소 깊이 보정** + **배근 방향(대각) 인식** — crossing_detector 가 쓴다 (ROS 의존 없음).

## 왜
RF-DETR 는 상자 중심이라 교차점이 수 mm 흔들린다. 깊이에서 상부근 점만 골라 **두 철근의 축**을 잡으면
그 교점이 교차점이다. 화면 전체 직선으로 잡으면 휜 철근에 약하고 축을 놓치면 교차점을 통째로 잃으므로
(2026-11-17 실측: s6 에서 1점 놓침), **검출점 주변만** 쓴다. 방향(배근각)은 화면 전체에서 한 번 잡는다
— 결속건 집게를 배근 **대각**에 맞추는 데 쓴다 (tying_planner `diag_mode`).

## 흐름
프레임마다 1회  `frame_model(depth, K)`
    깊이(중앙값, mm) → 점 솎기 → 데크 평면 RANSAC → 평면 위 높이 띠(상부근) → 평면 좌표 허프 → 두 방향
교차점마다     `refine(fm, cam_xyz)`
    반경 R 안 상부근 점 → 두 방향 법선 좌표의 **중앙값** = 두 철근 축 → 교점 (카메라 좌표 mm)

## 실측 검증 (2026-11-17, scripts/robot/local_refine.py · real_grid_perceive.py, 오늘 정지 촬영 9장면)
  · 배근각 같은 자리 반복 0.12~0.26°, 두 방향 사이각 90.2°, 상부근 데크 위 167~173mm
  · 보정량 0.4~5.9mm (5점 모두 성공), PC 기준 프레임 17ms + 교차점당 1.3ms
  ⚠ 정답 대비 정확도는 아직 모른다 — 기본은 **기록만** 하고, `local_refine_apply` 를 켜야 좌표를 바꾼다.
"""
import math

import numpy as np


def frame_model(depth, K, band=(135.0, 190.0), stride=3, roi_u=(260, 1020), iters=120, seed=0,
                roi_mask=None, refine_plane=False, auto_band=False):
    """프레임 공통 모델. 실패하면 (None, 사유).

    depth: 깊이 영상 (mm, 0 = 없음). K: (fx, fy, cx, cy) — **깊이 영상 화소 기준**.
    roi_u: 쓸 열 범위 (작업창 좌우 프레임 레일 제외). 깊이 해상도가 다르면 호출부가 비례로 넘긴다.
    """
    import cv2
    fx, fy, cx, cy = K
    d = np.asarray(depth, np.float32)[::stride, ::stride]
    v, u = np.nonzero((d > 200) & (d < 1100))
    u, v = u * stride, v * stride
    keep = (u > roi_u[0]) & (u < roi_u[1])
    if roi_mask is not None:                        # 다각형 ROI (깊이 화소 크기 bool 배열)
        keep &= roi_mask[v, u].astype(bool)
    u, v = u[keep], v[keep]
    if len(u) < 2000:
        return None, f'깊이 점 부족 ({len(u)})'
    D = np.asarray(depth, np.float32)[v, u]
    P = np.stack([(u - cx) * D / fx, (v - cy) * D / fy, D], 1)
    far = P[P[:, 2] > np.percentile(P[:, 2], 40)]
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        s = far[rng.choice(len(far), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0]); nn = np.linalg.norm(n)
        if nn < 1e-6:
            continue
        n = n / nn
        n = -n if n[2] > 0 else n                    # 카메라 쪽을 보게
        d0 = -float(n @ s[0])
        c = int(np.count_nonzero(np.abs(far @ n + d0) < 8.0))
        if best is None or c > best[0]:
            best = (c, n, d0)
    if best is None:
        return None, '데크 평면 못 찾음'
    _, n, d0 = best
    if refine_plane:
        # RANSAC 은 시드마다 다른 3점으로 평면을 잡아 **롤이 ±0.2° 흔들린다**
        #   (2026-12-02 실측, 시드 10개). 인라이어 전체로 SVD 를 다시 돌리면
        #   ±0.03° 로 준다 — Y 보정으로 2mm 요동이 0.3mm 가 된다.
        inl = far[np.abs(far @ n + d0) < 8.0]
        c0 = inl.mean(0)
        n2 = np.linalg.svd(inl - c0, full_matrices=False)[2][2]
        n = -n2 if n2[2] > 0 else n2
        d0 = -float(n @ c0)
    h = P @ n + d0
    if auto_band:
        # ⚠⚠ **상부근 높이는 현장마다 다르다.** 띠를 고정값(135~190)으로 두면
        #   틀린 것을 잡는다 — 2026-12-02 데크 트러스 테스트베드에서는 상부근이
        #   데크 위 **128mm** 인데 띠가 135~190 이라 **프레임 레일(154mm)** 을
        #   잡고 있었다. 그러면 hb·배근각·Q 가 전부 레일에서 나오고,
        #   drop_lower_layer 의 층 판정이 26mm 어긋난 기준으로 돈다.
        #   데크 위 60mm 이상에서 가장 높은 뚜렷한 봉우리를 상부근 윗면으로 본다.
        hh = h[(h > 60) & (h < 260)]
        hist, e = np.histogram(hh, bins=np.arange(60, 262, 2))
        pk = np.nonzero(hist > 0.25 * hist.max())[0]
        if len(pk):
            top = 0.5 * (e[pk.max()] + e[pk.max() + 1])
            band = (top - 25.0, top + 8.0)
    U = P[(h > band[0]) & (h < band[1])]
    if len(U) < 500:
        return None, f'상부근 점 부족 ({len(U)}) — 띠 {band} 확인'
    e1 = np.array([1.0, 0, 0]) - n[0] * n; e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
    Q = np.stack([U @ e1, U @ e2], 1)
    lo = Q.min(0); ij = (Q - lo).astype(int)
    img = np.zeros((ij[:, 1].max() + 1, ij[:, 0].max() + 1), np.uint8)
    img[ij[:, 1], ij[:, 0]] = 255
    img = cv2.dilate(img, np.ones((3, 3), np.uint8))
    L = cv2.HoughLines(cv2.Canny(img, 50, 150), 1, np.pi / 720, threshold=int(0.15 * min(img.shape)))
    if L is None:
        return None, '직선 못 찾음'
    fold = ((np.degrees(L[:, 0, 1]) + 90.0) % 180.0) % 90.0
    hist, e = np.histogram(fold, bins=180, range=(0, 90))
    k = int(np.argmax(hist)); f0 = 0.5 * (e[k] + e[k + 1])
    dd = ((fold - f0 + 45) % 90) - 45
    sel = np.abs(dd) < 2.0
    angp = f0 + float(np.median(dd[sel]))
    hb = float(np.median(U @ n + d0))
    t = math.radians(angp)
    dir1 = math.cos(t) * e1 + math.sin(t) * e2           # 배근 방향 1 (카메라 좌표 단위벡터)
    return dict(n=n, d0=d0, e1=e1, e2=e2, Q=Q, angp=angp, hb=hb, dir1=dir1,
                n_lines=int(sel.sum()), spread=float(np.std(dd[sel])),
                band=(float(band[0]), float(band[1]))), None


def refine(fm, cam_xyz, r_local=60.0, half_bar=14.0, min_pts=40):
    """카메라 3D 검출점(mm) → 보정 교차점(카메라 3D) 또는 None.

    **평면 위치만** 바꾸고 데크 위 높이는 검출점 그대로 둔다 — 결속 깊이는 캘리 모델이 검출점 깊이로
    계산하므로(stage_camera.yaml A 3행), 높이를 띠 평균으로 바꾸면 결속 깊이가 엉뚱하게 움직인다.
    """
    q0 = np.array([float(cam_xyz @ fm['e1']), float(cam_xyz @ fm['e2'])])
    L = fm['Q'][np.linalg.norm(fm['Q'] - q0, axis=1) < r_local] - q0
    if len(L) < min_pts:
        return None
    offs = []
    for base in (fm['angp'], fm['angp'] + 90.0):
        t = math.radians(base)
        nv = np.array([-math.sin(t), math.cos(t)])
        s = L @ nv
        sel = np.abs(s) < half_bar + 6
        if sel.sum() < 15:
            return None
        o = float(np.median(s[sel]))
        sel = np.abs(s - o) < half_bar                 # 중앙에 맞춰 한 번 더 고른다
        if sel.sum() < 15:
            return None
        offs.append((nv, float(np.median(s[sel]))))
    (n1, o1), (n2, o2) = offs
    q = q0 + np.linalg.solve(np.array([n1, n2]), np.array([o1, o2]))
    h_raw = float(cam_xyz @ fm['n'] + fm['d0'])           # 검출점의 데크 위 높이 (그대로)
    return q[0] * fm['e1'] + q[1] * fm['e2'] + fm['n'] * (h_raw - fm['d0'])

# ── 후보정 v2 — docs/design/REFINE_v2_20261202.md ────────────────────────
#
# v1(`refine`) 과의 차이, 그리고 **왜 바꾸는가**:
#   · v1 은 `fm['Q']`(평면 맞춤용 ROI 안, 3칸 솎음)를 쓴다 → 화면 가장자리에
#     점이 없어 자주 실패한다. 2026-12-02 scene_160901 에서 **12점 중 4점**만
#     성공했고, 실결속 로그에도 `국소 보정 기록만 — 1/16점` 이 반복됐다.
#     v2 는 검출 화소 주변 창을 **원해상도로 다시 읽는다** (12/12 성공).
#   · v1 은 **화소 깊이**에서 출발한다. 트러스 위 화소 깊이는 ±17mm 튄다 —
#     거기서 출발하면 v2 알고리즘을 써도 X 9.1mm·최대 40mm 로 나빠진다.
#     v2 는 **광선 ∩ (데크 평면 + 국소 윗면 높이)** 에서 출발한다.
#   · v1 은 철근 방향을 전역 `angp` 로 고정한다. v2 는 철근마다 국소 PCA 로
#     다시 맞춰(전역에서 12° 넘게 벗어나면 전역 유지) 비스듬한 가로근을 따라간다.
#
# ⚠⚠ **v2 는 캘리 모델의 입력 좌표 자체를 바꾼다.** 화소 깊이로 맞춘 기존
#   `stage_camera.yaml` 의 A·b 에 v2 좌표를 그대로 넣으면 안 된다. 켤 때는
#   반드시 v2 좌표로 A·b 를 다시 맞춘다 (문서 4-2).
# ⚠ 허용 이동 25mm 는 트러스 가닥 간격(30~40mm)보다 작지만 여유가 크지 않다.
#   옆 가닥으로 건너뛰는 사례가 있는지 `move_mm` 로 지켜볼 것.


def refine_v2(fm, cam_xyz, r_local=55.0, half_bar=11.0, iters=4, max_move=25.0,
              min_pts=25, max_dev_deg=12.0):
    """`refine` 과 같은 입·출력. 두 철근 방향을 국소 PCA 로 다시 맞춘다."""
    q0 = np.array([float(cam_xyz @ fm['e1']), float(cam_xyz @ fm['e2'])])
    L = fm['Q'][np.linalg.norm(fm['Q'] - q0, axis=1) < r_local] - q0
    if len(L) < min_pts:
        return None
    lines = []
    for base in (fm['angp'], fm['angp'] + 90.0):
        t = math.radians(base)
        dvec = np.array([math.cos(t), math.sin(t)])
        off = np.zeros(2)
        for it in range(iters):
            nv = np.array([-dvec[1], dvec[0]])
            sel = np.abs((L - off) @ nv) < half_bar + (6.0 if it == 0 else 0.0)
            if sel.sum() < 8:
                return None
            S = L[sel]
            c = S.mean(0)
            _, V = np.linalg.eigh(np.cov((S - c).T))
            dn = V[:, 1]
            if dn @ dvec < 0:
                dn = -dn
            # 전역 방향에서 너무 벗어나면 **국소 적합을 버린다** — 가닥 하나를
            #   따라가다 엉뚱한 선으로 끌려가는 것을 막는다.
            if math.degrees(math.acos(min(1.0, abs(float(dn @ dvec))))) < max_dev_deg:
                dvec = dn
            off = c - (c @ dvec) * dvec
        lines.append((dvec, off))
    (d1, o1), (d2, o2) = lines
    A = np.array([d1, -d2]).T
    if abs(np.linalg.det(A)) < 0.2:     # 두 선이 거의 평행 — 교점이 안 정해진다
        return None
    s, _ = np.linalg.solve(A, o2 - o1)
    q = o1 + s * d1
    if np.linalg.norm(q) > max_move:
        return None
    return cam_xyz + q[0] * fm['e1'] + q[1] * fm['e2']


def local_band_points(depth, K, fm, u, v, win_px=80):
    """검출 화소 주변 창에서 **원해상도로** 상부근 점을 다시 고른다.

    ⚠ `fm['Q']` 를 쓰지 않는다 — Q 는 평면 맞춤용 ROI 안이고 3칸 솎음이라
      가장자리에서 점이 없다 (성공 18/30, 정확도도 Y 5.7 로 나쁘다).
      ROI 는 **평면 맞춤 전용**이고 후보정은 ROI 와 무관하게 본다.
    반환: (Q[N,2] 평면 좌표, h[N] 데크 위 높이)
    """
    fx, fy, cx, cy = K
    H, W = depth.shape
    u0, u1 = max(0, int(u) - win_px), min(W, int(u) + win_px + 1)
    v0, v1 = max(0, int(v) - win_px), min(H, int(v) + win_px + 1)
    d = np.asarray(depth[v0:v1, u0:u1], np.float32)
    vv, uu = np.nonzero((d > 200) & (d < 1100))
    z = d[vv, uu]
    uu = uu + u0
    vv = vv + v0
    P = np.stack([(uu - cx) * z / fx, (vv - cy) * z / fy, z], 1)
    h = P @ fm['n'] + fm['d0']
    b = fm.get('band', (135.0, 190.0))
    s = (h > b[0]) & (h < b[1])
    return np.stack([P[s] @ fm['e1'], P[s] @ fm['e2']], 1), h[s]


def refine_local(depth, K, fm, u, v, **kw):
    """화소 (u,v) → 광선 ∩ 상부근 윗면에서 출발 → 주변 원해상도 점으로 v2.

    ⚠ v1 과 달리 **높이도 윗면으로 바꾼다** (화소 깊이를 안 쓴다).
    반환 (cam_xyz, 이동 mm) 또는 (None, 사유).
    """
    fx, fy, cx, cy = K
    n, d0 = fm['n'], fm['d0']
    Q, h = local_band_points(depth, K, fm, u, v)
    if len(Q) < 60:
        return None, f'점 부족 {len(Q)}'
    top = float(np.percentile(h, 80))
    ray = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    c0 = (top - d0) / float(n @ ray) * ray
    fm2 = dict(fm, Q=Q)
    r = refine_v2(fm2, c0, min_pts=60, half_bar=kw.get('half_bar', 11.0),
                  max_move=kw.get('max_move', 25.0))
    if r is None:
        return None, '선 못 찾음/이동 과다'
    return r, float(np.linalg.norm(r - c0))
