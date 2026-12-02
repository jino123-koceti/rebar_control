# 작업 카메라 ROI 적용안 — `grid_refine.frame_model` (2026-12-02)

> 상태: **제안 (미적용)**. 장비 코드는 바꾸지 않았다. 아래 "장비 확인 절차" 로 확인한 뒤 적용할 것.
> 근거 데이터: `data/calibration/recal_20261202/scene_{130521,135747,144521}` (오늘 캘리 장면 3곳)
> 분석(PC): `~/Isaac_sim_ws/scripts/robot/calib_bias/` · 그림: 이 폴더 `roi_20261202/`

---

## 1. 한 줄 요약

**지금 테스트베드에서 `frame_model` 의 "상부근 띠"(데크 위 135~190mm)는 철근이 아니라 프레임 레일을 잡고 있다.**
상부근은 데크 위 **약 130mm** 라 띠 밖에 있다. 그래서 `hb`(deck_h_mm ≈ 154)와 허프 배근각(대각 결속 건각)이
레일에서 나오고 있다. 다각형 ROI + 평면 다듬기 + 띠 자동 설정(아래 D안)으로 고치면
hb 가 실제 상부근(128~130mm)으로 오고, 롤 흔들림이 ±0.2° → ±0.03° 로 준다.

![상부근 점 비교](roi_20261202/band.jpg)
*`frame_model` 이 상부근으로 실제 쓰는 점. 위 = 장면 130521, 아래 = 144521.
왼쪽(A, 지금): 열 ROI(노란 세로선 u 260~1020) + 띠 135~190mm → 빨강 = 화면 위 모서리 **프레임 레일**과 가로근 윗면 일부뿐.
오른쪽(D, 제안): 다각형 ROI(노란 사다리꼴) + 결속건 상자 제외 + 띠 자동(오늘 108~143mm) → 초록 = **상부근 격자만**, 프레임 없음.*

---

## 2. 무엇이 영향을 받나 (`fm` 을 쓰는 곳)

| `fm` 값 | 쓰는 곳 | 지금 테스트베드에서 |
|---|---|---|
| `n`, `d0` (데크 평면) | `grid_info.normal_cam` → **1e08ed3 의 롤→Y 보정** (−10.73 mm/°) | 평면 자체는 맞다. 다만 RANSAC 시드에 따라 롤이 **±0.19~0.27°** 흔들림 → Y **±2~3mm** 흔들림 |
| `hb` (상부근 높이) | `drop_lower_layer` 의 `h_rel`, `deck_h_mm` | **틀림** — 레일 높이(≈154). 실제 교차점 h_rel 이 −17~−35mm 로 나오는 이유 |
| `angp`, `dir1` (배근각) | `diag_mode` 대각 건각 | **레일 직선 기반** — 장면마다 ±0.7~1.7° 흔들림 |
| `Q` (상부근 점) | `refine` (local_refine, 현재 apply 꺼짐) | 레일 점을 쓰고 있음 |

⚠ 11/17 테스트베드는 상부근이 데크 위 167~173mm 여서 띠 (135, 190) 가 맞았다. **현장마다 상부근 높이가 다르므로 띠를 고정값으로 두면 안 된다.**

---

## 3. 비교 결과 (장비 `grid_refine.py` 그대로, PC 에서 시드 10개)

| 안 | 내용 | 롤 흔들림 | hb [mm] | 배근각 흔들림 | 실패 |
|---|---|---|---|---|---|
| A | 장비 현재 (열 ROI 260~1020, 띠 135~190) | ±0.19 / ±0.18 / ±0.27° | 153~155 (레일) | ±0.7 / ±0.9 / ±1.7° | 0 |
| B | A + 평면 인라이어 SVD 다듬기 | ±0.02 / ±0.07 / ±0.06° | 153~155 (레일) | ±0.8 / ±0.4 / ±0.1° | 0 |
| C | B + 다각형 ROI (띠 고정) | — | — | — | **10/10 실패** (띠 안에 점 없음) |
| **D** | **B + 다각형 ROI + 띠 자동** | **±0.03 / ±0.03 / ±0.02°** | **127.5 / 129.7 / 127.8** | ±0.8 / ±0.9 / ±0.04° | 0 |
| E | B + 열 ROI + 띠 자동 (다각형 없이) | ±0.02 / ±0.07 / ±0.06° | 130~134 | 장면1 **−5.5°** (레일 섞임) | 0 |

(값은 장면 130521 / 135747 / 144521 순)

- **ROI 만 좁히면(C) 오히려 깨진다** — 띠가 레일 높이에 맞춰져 있어서 ROI 안에 띠 점이 없다. **ROI 와 띠 자동은 같이 넣어야 한다.**
- **띠 자동만 하면(E) 레일이 섞여 배근각이 튄다** — 다각형 ROI 도 필요.
- 위치 캘리 정확도(짝 25개, 장면 빼고 예측)는 ROI 유무로 차이 없음 (X 4.3 / Y 10.0 / Z 3.1mm). ROI 의 효과는 **롤·hb·배근각의 안정성**이다.

---

## 4. ROI 정의

컬러 1280×800 화소 기준 (깊이 해상도가 다르면 비례 환산 — 호출부의 `scale` 사용).

```yaml
# crossing_detector 파라미터 제안 (기본값 = 꺼짐 → 지금 동작 그대로)
refine_roi_poly:   [430, 70, 900, 70, 1030, 580, 260, 580]   # 시계방향 4점 (u,v)… 프레임 레일 안쪽, 앞쪽 합판 제외
refine_roi_gun:    [590, 0, 920, 230]                         # 검출 자세(X0·Y175·1번)에서 결속건이 보이는 사각형 (u0,v0,u1,v1)
refine_plane_svd:  false     # true = RANSAC 뒤 인라이어로 평면 다시 맞춤 (롤 흔들림 ±0.2 → ±0.03°)
refine_band_auto:  false     # true = 상부근 띠를 높이 히스토그램 봉우리로 자동 (top−25 ~ top+8 mm)
```

![ROI](roi_20261202/roi.jpg)
*노란 사다리꼴 = 다각형 ROI. 레일·결속건·앞쪽 합판이 빠진다.*

**주의**
- ROI 는 **카메라 장착 상태 기준**이다. 오늘 아침처럼 카메라가 1.5° 틀어지면(레일 15px 이동) 여유가 줄어든다 — 장착이 바뀌면 다시 그릴 것.
  확인 도구: `~/Isaac_sim_ws/scripts/robot/calib_bias/cam_mount_check.py 기준.png 지금.png` (PC)
- `refine_roi_gun` 은 **검출 자세(X0·Y175·1번)** 에서만 맞다. 검출은 항상 이 자세에서 한다는 전제.
- 데크 평면 RANSAC 은 ROI 안 점만 쓴다. ROI 안 데크가 충분히 보이는지(점 2000개 이상) 확인 — 오늘 3장면 모두 충분.

---

## 5. 코드 변경안 (`rebar_vision/grid_refine.py`)

`frame_model` 에 인자 3개 추가. **기본값이면 지금과 똑같이 동작**한다.

```python
def frame_model(depth, K, band=(135.0, 190.0), stride=3, roi_u=(260, 1020), iters=120, seed=0,
                roi_mask=None, refine_plane=False, auto_band=False):
    ...
    keep = (u > roi_u[0]) & (u < roi_u[1])
    if roi_mask is not None:                        # 다각형 ROI (깊이 화소 크기 bool 배열)
        keep &= roi_mask[v, u].astype(bool)
    ...
    _, n, d0 = best
    if refine_plane:                                # RANSAC 인라이어로 평면 다시 맞춤
        inl = far[np.abs(far @ n + d0) < 8.0]
        c0 = inl.mean(0); n2 = np.linalg.svd(inl - c0, full_matrices=False)[2][2]
        n = -n2 if n2[2] > 0 else n2; d0 = -float(n @ c0)
    h = P @ n + d0
    if auto_band:                                   # 데크 위 60mm 이상에서 가장 높은 뚜렷한 봉우리 = 상부근 윗면
        hh = h[(h > 60) & (h < 260)]
        hist, e = np.histogram(hh, bins=np.arange(60, 262, 2))
        pk = np.nonzero(hist > 0.25 * hist.max())[0]
        if len(pk):
            top = 0.5 * (e[pk.max()] + e[pk.max() + 1])
            band = (top - 25.0, top + 8.0)
    U = P[(h > band[0]) & (h < band[1])]
    ...
    return dict(..., band=band)                     # 실제 쓴 띠를 grid_info 에 남긴다
```

`crossing_detector.py` 호출부 (현재 461~468행 근처):

```python
poly = [int(x) for x in g('refine_roi_poly').value]
mask = None
if len(poly) >= 6:
    mask = np.zeros(dimg.shape[:2], np.uint8)
    pts = (np.array(poly, np.float32).reshape(-1, 2) * np.array(scale, np.float32)).astype(np.int32)
    cv2.fillPoly(mask, [pts], 1)
    gb = [int(x) for x in g('refine_roi_gun').value]
    if len(gb) == 4:
        mask[int(gb[1]*scale[1]):int(gb[3]*scale[1]), int(gb[0]*scale[0]):int(gb[2]*scale[0])] = 0
fm, fm_why = frame_model(np.asarray(dimg, np.float32), Kd, band=tuple(band),
                         roi_u=(roi[0] * scale[0], roi[1] * scale[0]) if mask is None else (0, 1e9),
                         roi_mask=mask,
                         refine_plane=bool(g('refine_plane_svd').value),
                         auto_band=bool(g('refine_band_auto').value))
```

`grid_info` 에 `band` 와 `roi` 사용 여부를 함께 기록해 두면 나중에 비교가 쉽다.

---

## 6. 장비 확인 절차 (적용 전)

브랜치 `feature/diag-tying`, 파라미터 기본 꺼짐으로 빌드. 노드 재시작이 필요하면 사용자 허락 후.

1. **오프라인 확인 (모터 없음)** — 5절 변경을 `grid_refine.py` 에 넣은 뒤(전체 파일: `roi_20261202/grid_refine_proposed.py`, 현재 장비 파일 + 5절 변경만),
   오늘 장면으로 A/D 비교를 장비에서 그대로 재현. PC 에서 같은 코드로 돌린 결과는 3절 표와 같다:
   ```bash
   cd ~/ros2_ws/src/rebar_control
   python3 - <<'EOF'
   import sys, json, cv2, numpy as np
   sys.path.insert(0, 'src/rebar_vision')
   from rebar_vision.grid_refine import frame_model
   P = np.array([(430,70),(900,70),(1030,580),(260,580)], np.int32)
   for sc in ['scene_130521','scene_135747','scene_144521']:
       d = f'data/calibration/recal_20261202/{sc}'
       D = cv2.imread(f'{d}/depth_u16.png', -1).astype(np.float32)
       k = json.load(open(f'{d}/meta.json'))['color_intrinsics']; K = (k['fx'],k['fy'],k['cx'],k['cy'])
       m = np.zeros(D.shape, np.uint8); cv2.fillPoly(m, [P], 1); m[0:230, 590:920] = 0
       for nm, kw in [('A', {}), ('D', dict(roi_mask=m, roi_u=(0,1e9), refine_plane=True, auto_band=True))]:
           r = [frame_model(D, K, seed=s, **kw)[0] for s in range(10)]
           roll = [np.degrees(np.arctan2(f['n'][0], -f['n'][2])) for f in r if f]
           print(sc, nm, f"롤 {np.mean(roll):.2f}±{np.std(roll):.3f}  hb {np.mean([f['hb'] for f in r if f]):.1f}  성공 {len(roll)}/10")
   EOF
   ```
   기대: D 에서 hb 127~130, 롤 흔들림 ≤ 0.05°, 성공 10/10.

2. **온라인 확인 (검출만, 모터 없음)** — 검출 자세에서 `/rebar/detect` 5회 (트리거는 사용자 허락 후):
   - `grid_info.deck_h_mm` ≈ 상부근 높이(오늘 테스트베드 ~130), 5회 범위 ≤ 2mm
   - `normal_cam` 으로 계산한 롤 5회 범위 ≤ 0.1°
   - 배근각이 화면에서 본 트러스 방향과 맞는지 `detect_debug.png` 로 눈 확인
   - 교차점 `h_rel_mm` 이 0 근처(±10)로 오는지 — 지금은 −17~−35
3. **롤→Y 계수 재적합** — 1e08ed3 의 −10.73 mm/° 는 A안(흔들리는) 롤로 맞춘 값이다. D안 롤은 장면당 최대 0.15° 다르게 나오므로 **D 로 바꾸면 계수도 다시 맞춰야 한다** (오늘 짝 24개 + `recal_collect` 장면 meta 로 가능).
4. **대각 결속 확인** — `diag_mode` 가 쓰는 배근각이 바뀌므로, 실제 결속 전에 건 끈 채 건각만 확인.

## 7. 되돌리기

파라미터 4개를 기본값(`[]`, `[]`, `false`, `false`)으로 두면 지금 동작과 같다. 코드를 되돌릴 필요 없음.

---

## 8. 참고 — 같이 확인된 것 (2026-12-02)

- 프레임 잡음 제거(ROI)는 **위치 캘리 정확도에는 영향이 없다** (실데이터·아이작심 모두). 자리별 Y ±10mm 편향은 영상 처리가 아니라 기구(유격·비틀림) 쪽일 가능성이 높다 — 아이작심에서 장비 전체가 강체로 ±2° 기울어도 위치 오차는 1°당 0.2mm 이하.
- 확정 시험: 로봇 자리마다 검출 자세에서 결속건 끝 사진 (Z 0 / Z −60). 끝이 화면에서 움직이면 기구 쏠림.
