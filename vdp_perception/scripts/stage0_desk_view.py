#!/usr/bin/env python3
"""
0단계: 높이 0.75m 책상 위 컵이 카메라에 보이는지 확인한다.

사용: python3 scripts/stage0_desk_view.py   (시뮬만 켜져 있으면 된다)
컵까지 수평 거리와, 책상 앞 모서리에서 컵이 안쪽으로 들어간 거리를 바꿔 가며 찍는다.
보이는 비율 = 책상을 치우고 찍은 컵 실루엣 화소 중, 책상이 있어도 색이 그대로인 화소의 비율.
"""
import os

import cv2
import numpy as np
import rclpy
from simtools import CAM_FRAME, gt_box, make_T, RosSide, SimWorld

DESK_H, CUP = 0.75, 'cup_blue'


def main():
    out = 'docs/results/stage0'
    rclpy.init()
    sim, ros = SimWorld(), RosSide(depth=True)
    T_wc = make_T(*sim.pose('rosbot')) @ ros.tf_mat('base_link', CAM_FRAME)
    cam = T_wc[:3, 3]
    print(f'카메라 높이 {cam[2]:.3f}m, 책상 {DESK_H}m')
    sim.park()
    print('| 수평 거리 | 모서리에서 안쪽 | 컵이 화면 안 | 보이는 비율 |\n|---|---|---|---|')
    tiles = []
    for d in (0.5, 1.0, 2.0):
        for inset in (0.07, 0.15, 0.30):
            x, y = cam[0] + d, cam[1]
            sim.set_pose('desk', x - inset + 0.3, y, DESK_H - 0.015)
            sim.set_pose(CUP, x, y, DESK_H, 1.57)
            t = sim.sim_time + 0.1
            rgb = ros.bridge.imgmsg_to_cv2(ros.wait_frame('rgb', t), 'bgr8').copy()
            b = gt_box(CUP, sim.pose(CUP), T_wc)
            # 상판이 없을 때의 실루엣을 기준으로 삼는다
            sim.park('desk')
            t = sim.sim_time + 0.1
            ref = ros.bridge.imgmsg_to_cv2(ros.wait_frame('depth', t), 'passthrough')
            ref_rgb = ros.bridge.imgmsg_to_cv2(ros.wait_frame('rgb', t), 'bgr8')
            vis, inside = 0.0, '아니오'
            if b:
                x1, y1, x2, y2 = (int(v) for v in b)
                roi = np.s_[y1:y2, x1:x2]
                cup = np.isfinite(ref[roi]) & (ref[roi] < d + 0.6)
                same = np.abs(rgb[roi].astype(int) - ref_rgb[roi]).max(axis=2) < 12
                vis = (cup & same).sum() / max(cup.sum(), 1)
                inside = '일부(위쪽 잘림)' if y1 <= 0 else '예'
                cv2.rectangle(rgb, (x1, y1), (x2, y2), (0, 0, 255), 1)
            print(f'| {d}m | {inset * 100:.0f}cm | {inside} | {vis:.0%} |', flush=True)
            cv2.putText(rgb, f'd={d}m inset={inset * 100:.0f}cm visible={vis:.0%}', (20, 700),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 200), 3)
            tiles.append(cv2.resize(rgb, (480, 270)))
    cv2.imwrite(os.path.join(out, 'desk_view.jpg'),
                np.vstack([np.hstack(tiles[i:i + 3]) for i in (0, 3, 6)]))
    sim.park()


if __name__ == '__main__':
    main()
    os._exit(0)
