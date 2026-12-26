#!/usr/bin/env python3
"""
1단계 촬영: 거리마다 컵/사람 자세를 바꿔 가며 사진을 찍고 정답 박스를 저장한다.

사용: python3 scripts/stage1_capture.py --models cup_blue,person_stand --n 20
결과: <out>/<모델>_<거리>_<번호>.jpg 와 meta_<모델>.json (기본 out=/tmp/vdp_eval/stage1)
거리 = 카메라에서 물체 중심축까지의 수평 거리.
"""
import argparse
import json
import math
import os

import cv2
import numpy as np
import rclpy
from simtools import CAM_FRAME, gt_box, make_T, MODELS, PARK, RosSide, SimWorld

DIST = {'cup': (0.5, 1.0, 1.5, 2.0, 3.0), 'person': (1.0, 2.0, 3.0, 5.0)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--models', default='cup_blue,person_stand')
    ap.add_argument('--n', type=int, default=20)
    ap.add_argument('--out', default='/tmp/vdp_eval/stage1')
    ap.add_argument('--dist', type=float, default=0.0, help='이 거리만 찍는다')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    sim, ros = SimWorld(), RosSide()
    rng = np.random.default_rng(a.seed)
    T_base_cam = ros.tf_mat('base_link', CAM_FRAME)
    for name in a.models.split(','):
        sim.park(*PARK)
        cls = MODELS[name][0]
        meta = []
        for d in ([a.dist] if a.dist else DIST[cls]):
            for i in range(a.n):
                T_wc = make_T(*sim.pose('rosbot')) @ T_base_cam
                cam = T_wc[:3, 3]
                fwd = math.atan2(T_wc[1, 2], T_wc[0, 2])
                ang = fwd + math.radians(rng.uniform(-20, 20))
                x, y = cam[0] + d * math.cos(ang), cam[1] + d * math.sin(ang)
                yaw = rng.uniform(-math.pi, math.pi)
                if cls == 'cup':
                    sim.place_cup(name, x, y, yaw)
                else:
                    sim.set_pose(name, x, y, 0, yaw)
                m = ros.wait_frame('rgb', sim.sim_time + 0.08)
                f = f'{name}_{d:.1f}_{i:02d}.jpg'
                cv2.imwrite(os.path.join(a.out, f), ros.bridge.imgmsg_to_cv2(m, 'bgr8'),
                            [cv2.IMWRITE_JPEG_QUALITY, 95])
                meta.append({'file': f, 'model': name, 'cls': cls, 'dist': d,
                             'box': gt_box(name, sim.pose(name), T_wc)})
        with open(os.path.join(a.out, f'meta_{name}.json'), 'w') as fp:
            json.dump(meta, fp)
        print(name, len(meta), '장', flush=True)
    sim.park(*PARK)


if __name__ == '__main__':
    main()
    os._exit(0)
