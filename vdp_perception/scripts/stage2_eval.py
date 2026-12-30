#!/usr/bin/env python3
"""
2단계 평가: 로봇 정지 상태에서 3D 위치 오차를 거리별로 잰다.

사용: python3 scripts/stage2_eval.py      (시뮬과 perception.launch.py가 켜져 있어야 한다)
기준점은 물체 중심축이다. 컵은 3D 오차, 사람은 수평(xy) 오차로 판정한다. 사람의 높이는
박스가 화면 위에서 잘리면 뜻이 없기 때문이다.
오차를 둘로 나눈다.
  perception_err : 출력(odom) -> base_link(TF) -> world(정답 로봇 자세)로 옮겨 정답과 비교
  odom_err       : TF의 로봇 위치와 정답 로봇 위치의 차이
"""
import argparse
import csv
import math
import os

import numpy as np
import rclpy
from rclpy.time import Time
from simtools import (CAM_FRAME, make_T, model_center, MODELS, RosSide, SimWorld, sleep_sim,
                      TrackListener)

PAIRS = [(0.5, 1.0), (1.0, 2.0), (1.5, 3.0), (2.0, 5.0)]      # (컵 거리, 사람 거리)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=5)
    ap.add_argument('--cup', default='cup_blue')
    ap.add_argument('--person', default='person_stand')
    ap.add_argument('--out', default='docs/results/stage2')
    ap.add_argument('--tag', default='')
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    sim, ros = SimWorld(), RosSide(rgb=False)
    tl = TrackListener(ros)
    rng = np.random.default_rng(a.seed)
    T_bc = ros.tf_mat('base_link', CAM_FRAME)
    rows = []
    sim.park()
    for dc, dp in PAIRS:
        for k in range(a.trials):
            T_wb = make_T(*sim.pose('rosbot'))
            T_wc = T_wb @ T_bc
            cam, fwd = T_wc[:3, 3], math.atan2(T_wc[1, 2], T_wc[0, 2])
            ac = fwd - math.radians(rng.uniform(0, 20))
            ap_ = fwd + math.radians(rng.uniform(8, 25))
            sim.place_cup(a.cup, cam[0] + dc * math.cos(ac), cam[1] + dc * math.sin(ac),
                          rng.uniform(-3.1, 3.1))
            sim.set_pose(a.person, cam[0] + dp * math.cos(ap_), cam[1] + dp * math.sin(ap_), 0,
                         rng.uniform(-3.1, 3.1))
            sleep_sim(sim, 1.0)
            t0 = sim.sim_time
            sleep_sim(sim, 1.5)
            T_ob = ros.tf_mat('odom', 'base_link', Time())
            frames = [m for m in tl.msgs if m[0] > t0]
            for name, d in ((a.cup, dc), (a.person, dp)):
                gt = model_center(name, sim.pose(name))
                odom_err = np.linalg.norm(T_ob[:2, 3] - T_wb[:2, 3])
                n = 0
                for _, _, objs in frames:
                    best = None
                    for o in objs:
                        if o['class'] != MODELS[name][0] or o['since_seen'] > 0:
                            continue
                        p = T_wb @ np.linalg.inv(T_ob) @ np.append(o['position'], 1.0)
                        e = p[:3] - gt
                        if np.hypot(*e[:2]) < 1.0 and (best is None or
                                                       np.hypot(*e[:2]) < np.hypot(*best[:2])):
                            best = e
                    if best is not None:
                        n += 1
                        rng_dir = (gt - cam)[:2] / np.linalg.norm((gt - cam)[:2])
                        rows.append([MODELS[name][0], name, d, k, np.linalg.norm(best),
                                     np.hypot(*best[:2]), best[:2] @ rng_dir, best[2], odom_err])
                if n == 0:
                    rows.append([MODELS[name][0], name, d, k] + [float('nan')] * 5)
    sim.park()
    with open(os.path.join(a.out, f'position_error{a.tag}.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(['class', 'model', 'distance_m', 'trial', 'err_3d_m', 'err_xy_m',
                    'err_along_ray_m', 'err_z_m', 'odom_err_m'])
        w.writerows([r[:4] + [f'{v:.4f}' for v in r[4:]] for r in rows])
    print(f'출력 주기 {tl.rate():.1f}Hz')
    print('| 물체 | 거리 | 표본 | 3D 평균 | 3D 최대 | xy 평균 | xy 최대 | 시선방향 평균 | '
          '잡힌 배치 | odom 오차 |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for cls, name in (('cup', a.cup), ('person', a.person)):
        for d in sorted({r[2] for r in rows if r[0] == cls}):
            r = np.array([x[3:] for x in rows if x[0] == cls and x[2] == d], float)
            g = r[~np.isnan(r[:, 1])]
            if len(g) == 0:
                print(f'| {name} | {d} | 0 | - | - | - | - | - | 0/{a.trials} | - |')
                continue
            print(f'| {name} | {d} | {len(g)} | {g[:, 1].mean() * 100:.1f}cm | '
                  f'{g[:, 1].max() * 100:.1f}cm | {g[:, 2].mean() * 100:.1f}cm | '
                  f'{g[:, 2].max() * 100:.1f}cm | {g[:, 3].mean() * 100:+.1f}cm | '
                  f'{len(set(g[:, 0]))}/{a.trials} | {g[:, 5].mean() * 100:.2f}cm |', flush=True)


if __name__ == '__main__':
    main()
    os._exit(0)
