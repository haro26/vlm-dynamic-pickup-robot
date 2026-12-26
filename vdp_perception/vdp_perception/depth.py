"""박스 안에서 물체까지의 대표 깊이를 뽑는다. ROS와 무관하다."""
import numpy as np


def box_depth(depth, box, center_ratio=0.4, min_depth=0.3, max_depth=20.0,
              min_pixels=8, min_valid_ratio=0.2, gap=0.2, min_cluster_ratio=0.25,
              max_samples=4000):
    """
    박스 중앙부 깊이의 중앙값(m)을 돌려준다. 믿을 수 없으면 None.

    1) 박스 가운데 center_ratio 부분만 본다.
    2) NaN, inf, [min_depth, max_depth] 밖의 값을 버린다. 남은 화소가 min_pixels개 또는
       min_valid_ratio 비율보다 적으면 None.
    3) 배경 섞임 처리: 깊이를 정렬해 gap(m) 이상 벌어진 곳에서 끊어 덩어리로 나누고,
       비율이 min_cluster_ratio 이상인 덩어리 중 가장 가까운 것의 중앙값을 쓴다.
       물체는 배경보다 앞에 있고, 소수의 앞쪽 잡음 화소는 비율 조건에서 걸러진다.
    """
    h, w = depth.shape[:2]
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    hw = max((x2 - x1) * center_ratio / 2, 1.0)
    hh = max((y2 - y1) * center_ratio / 2, 1.0)
    u1, u2 = int(max(np.floor(cx - hw), 0)), int(min(np.ceil(cx + hw), w))
    v1, v2 = int(max(np.floor(cy - hh), 0)), int(min(np.ceil(cy + hh), h))
    if u2 <= u1 or v2 <= v1:
        return None
    roi = depth[v1:v2, u1:u2]
    step = max(1, int(np.sqrt(roi.size / max_samples)))
    roi = roi[::step, ::step].ravel()
    ok = np.isfinite(roi)
    ok[ok] &= (roi[ok] >= min_depth) & (roi[ok] <= max_depth)
    z = np.sort(roi[ok])
    if len(z) < min_pixels or len(z) < min_valid_ratio * roi.size:
        return None
    for c in np.split(z, np.nonzero(np.diff(z) > gap)[0] + 1):
        if len(c) >= min_cluster_ratio * len(z) and len(c) >= min(min_pixels, len(z)):
            return float(np.median(c))
    return None
