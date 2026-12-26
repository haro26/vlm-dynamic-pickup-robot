#!/usr/bin/env python3
"""
3단계 비교: 같은 2D 검출 기록에 ByteTrack을 돌려 3D 거리 기반 추적과 ID 유지를 비교한다.

사용: ~/venvs/vdp_perception/bin/python scripts/stage3_compare_bytetrack.py
stage3_eval.py가 /tmp/vdp_eval/stage3에 남긴 기록을 읽는다. 시험 장면에는 클래스마다
물체가 하나뿐이라, 한 시험에서 나온 ID가 1개면 유지, 2개 이상이면 바뀐 것이다.
"""
import csv
import glob
import json
import os
from types import SimpleNamespace

import numpy as np
from ultralytics.engine.results import Boxes
from ultralytics.trackers.byte_tracker import BYTETracker

FPS = 8      # 실측 처리 주기
CLS = {'person': 0, 'cup': 41}


def bytetrack_ids(dets, buffer_s):
    # 신뢰도 기준은 detector 설정(컵 0.10)에 맞췄다. 나머지는 ultralytics 기본값.
    # track_buffer는 30fps 기준 프레임 수라서 frame_rate로 환산된다.
    args = SimpleNamespace(track_high_thresh=0.10, track_low_thresh=0.05, new_track_thresh=0.10,
                           track_buffer=int(buffer_s * 30), match_thresh=0.8, fuse_score=True)
    # 클래스마다 추적기를 따로 둔다. 3D 추적기가 클래스를 섞지 않는 것과 조건을 맞춘다.
    out = {}
    for c, cid in CLS.items():
        try:
            tr = BYTETracker(args, frame_rate=FPS)
        except TypeError:
            tr = BYTETracker(args)
            tr.max_time_lost = int(buffer_s * FPS)
        seen = []
        for _, d in dets:
            rows = [[x - w / 2, y - h / 2, x + w / 2, y + h / 2, s, cid]
                    for k, s, x, y, w, h in d if k == c]
            res = Boxes(np.array(rows, np.float32).reshape(-1, 6), (720, 1280))
            for t in tr.update(res):
                if int(t[4]) not in seen:
                    seen.append(int(t[4]))
        out[c] = seen
    return out


rows = []
for f in sorted(glob.glob('/tmp/vdp_eval/stage3/*.json')):
    test = os.path.basename(f)[:-5]
    for k, trial in enumerate(json.load(open(f))):
        b = bytetrack_ids(trial['dets'], 3.0)
        for c, ids in trial['ids_3d'].items():
            rows.append([test, k, c, len(trial['dets']), len(b[c]), len(ids)])
os.makedirs('docs/results/stage3', exist_ok=True)
with open('docs/results/stage3/compare_bytetrack.csv', 'w') as fp:
    w = csv.writer(fp)
    w.writerow(['test', 'trial', 'class', 'frames', 'ids_bytetrack_2d', 'ids_3d'])
    w.writerows(rows)
print('| 시험 | 클래스 | 횟수 | ByteTrack(2D) ID 유지 | 3D 추적 ID 유지 | ByteTrack 평균 ID 수 |')
print('|---|---|---|---|---|---|')
for key in sorted({(r[0], r[2]) for r in rows}):
    r = [x for x in rows if (x[0], x[2]) == key]
    print(f'| {key[0]} | {key[1]} | {len(r)} | {sum(x[4] == 1 for x in r)}/{len(r)} | '
          f'{sum(x[5] == 1 for x in r)}/{len(r)} | {np.mean([x[4] for x in r]):.1f} |')
