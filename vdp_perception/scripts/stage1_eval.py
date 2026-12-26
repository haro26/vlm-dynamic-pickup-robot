#!/usr/bin/env python3
"""
1단계 평가: 저장한 사진으로 검출률, 오검출, 처리 시간을 잰다. 가상환경 파이썬으로 실행한다.

사용: ~/venvs/vdp_perception/bin/python scripts/stage1_eval.py --images /tmp/vdp_eval/holdout
검출과 오검출 기준은 matches() 설명 참고. 오검출 = 어느 정답과도 맞지 않는 컵/사람 박스.
"""
import argparse
import csv
import glob
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from vdp_perception.detectors import create_detector  # noqa: E402

import cv2  # noqa: E402, I100
import numpy as np  # noqa: E402


def matches(det, gt):
    """
    검출 박스가 정답 물체의 것인가.

    정답 박스는 모델의 3D 경계 상자를 투영한 것이라 자세에 따라 실제보다 최대 3배쯤 크다.
    그래서 IoU 대신 '검출 박스의 70% 이상이 정답 안에 있고, 정답 면적의 15% 이상'으로 본다.
    """
    w = min(det[2], gt[2]) - max(det[0], gt[0])
    h = min(det[3], gt[3]) - max(det[1], gt[1])
    if w <= 0 or h <= 0:
        return False
    area = (det[2] - det[0]) * (det[3] - det[1])
    return w * h >= 0.7 * area and area >= 0.15 * (gt[2] - gt[0]) * (gt[3] - gt[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='/tmp/vdp_eval/stage1')
    ap.add_argument('--model', default='yolo26n')
    ap.add_argument('--backend', default='onnx')
    ap.add_argument('--imgsz', type=int, default=1280)
    ap.add_argument('--conf', type=float, default=0.3, help='사람 신뢰도')
    ap.add_argument('--conf-cup', type=float, default=0.10)
    ap.add_argument('--threads', type=int, default=4)
    ap.add_argument('--out', default='docs/results/stage1')
    ap.add_argument('--tag', default='')
    ap.add_argument('--time-only', type=int, default=0, help='N장만 돌려 시간만 잰다')
    a = ap.parse_args()
    meta = [m for f in sorted(glob.glob(os.path.join(a.images, 'meta_*.json')))
            for m in json.load(open(f))]
    det = create_detector(a.model, a.backend, a.imgsz, a.conf, threads=a.threads,
                          class_conf={'cup': a.conf_cup})
    name = f'{a.model}_{a.backend}_{a.imgsz}{a.tag}'
    img0 = cv2.imread(os.path.join(a.images, meta[0]['file']))
    for _ in range(3):
        det(img0)
    if a.time_only:
        meta = meta[::max(1, len(meta) // a.time_only)]
    stats, times = {}, []
    for m in meta:
        img = cv2.imread(os.path.join(a.images, m['file']))
        t0 = time.perf_counter()
        dets = det(img)
        times.append((time.perf_counter() - t0) * 1e3)
        s = stats.setdefault((m['cls'], m['model'], m['dist']), [0, 0, 0, []])
        s[0] += 1
        good = [d for d in dets if d.cls == m['cls'] and m['box'] and matches(d.box, m['box'])]
        s[1] += bool(good)
        s[2] += sum(1 for d in dets if d not in good)
        if good:
            s[3].append(max(d.score for d in good))
    ms = np.array(times)
    print(f'{name} conf={a.conf}/{a.conf_cup} thr={a.threads}: 평균 {ms.mean():.1f}ms '
          f'p95 {np.percentile(ms, 95):.1f}ms n={len(ms)}')
    if a.time_only:
        return
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, f'detect_{name}.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(['class', 'model', 'distance_m', 'images', 'detected', 'rate',
                    'false_positives', 'mean_score', 'conf_thr', 'mean_ms'])
        for (c, mo, d), (n, k, fp, sc) in sorted(stats.items()):
            w.writerow([c, mo, d, n, k, f'{k / n:.2f}', fp,
                        f'{np.mean(sc):.2f}' if sc else '',
                        a.conf_cup if c == 'cup' else a.conf, f'{ms.mean():.1f}'])
            print(f'  {c:6s} {mo:14s} {d:.1f}m {k:2d}/{n} = {k / n:4.0%} 오검출 {fp} '
                  f'점수 {np.mean(sc) if sc else 0:.2f}')


if __name__ == '__main__':
    main()
