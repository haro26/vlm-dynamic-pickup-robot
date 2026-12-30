#!/usr/bin/env python3
"""
0단계: 센서 토픽 주기(벽시계 기준), RTF, camera_info, depth, TF를 재고 이미지를 남긴다.

사용: python3 scripts/stage0_check.py --out docs/results/stage0 --tag default
시뮬이 켜져 있어야 한다. 시스템 파이썬으로 실행 가능.
"""
import argparse
import csv
import os
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_ros import Buffer, TransformListener

RGB = '/zed/zed_node/rgb/color/rect/image'
RGB_INFO = '/zed/zed_node/rgb/color/rect/camera_info'
DEPTH = '/zed/zed_node/depth/depth_registered'
DEPTH_INFO = '/zed/zed_node/depth/camera_info'


class Meter(Node):
    def __init__(self, topics, reliable):
        super().__init__('stage0_check')
        self.last, self.wall, self.stamps, self.clock = {}, {}, {}, []
        for name, typ in topics:
            self.wall[name], self.stamps[name] = [], []
            self.create_subscription(
                typ, name, lambda m, n=name: self.on_msg(n, m),
                QoSProfile(depth=5) if reliable else qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def on_msg(self, name, msg):
        self.last[name] = msg
        self.wall[name].append(time.monotonic())
        self.stamps[name].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def on_clock(self, msg):
        self.clock.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9))


def measure(topics, seconds, reliable=True):
    node = Meter(topics, reliable)
    end = time.monotonic() + seconds + 2.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    rows = []
    c = node.clock
    rtf = (c[-1][1] - c[0][1]) / (c[-1][0] - c[0][0]) if len(c) > 1 else float('nan')
    for name, _ in topics:
        w, s = node.wall[name], node.stamps[name]
        if len(w) > 1:
            rows.append((name, len(w), (len(w) - 1) / (w[-1] - w[0]),
                         (len(s) - 1) / (s[-1] - s[0]), max(np.diff(w))))
        else:
            rows.append((name, len(w), 0.0, 0.0, float('nan')))
    return node, rtf, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='docs/results/stage0')
    ap.add_argument('--tag', default='default')
    ap.add_argument('--seconds', type=float, default=8.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    both = [(RGB, Image), (DEPTH, Image)]
    full = both + [(RGB_INFO, CameraInfo), (DEPTH_INFO, CameraInfo), ('/scan', LaserScan)]
    out = []
    for label, topics in (
            ('rgb+depth best_effort', both), ('rgb+depth', both), ('all', full)):
        node, rtf, rows = measure(topics, a.seconds, 'best_effort' not in label)
        for r in rows:
            print(f'{label:21s} RTF={rtf:.2f} {r[0]:45s} n={r[1]:4d} wall={r[2]:5.1f}Hz '
                  f'sim={r[3]:5.1f}Hz max_gap={r[4]:.2f}s')
            out.append([label, f'{rtf:.3f}', r[0], r[1], f'{r[2]:.2f}', f'{r[3]:.2f}',
                        f'{r[4]:.3f}'])
        if label != 'all':
            node.destroy_node()
    with open(os.path.join(a.out, f'rates_{a.tag}.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(['subscribed', 'rtf', 'topic', 'n', 'wall_hz', 'stamp_hz', 'max_gap_s'])
        w.writerows(out)

    for n in (RGB_INFO, DEPTH_INFO):
        m = node.last.get(n)
        if m:
            print(n, m.header.frame_id, m.width, m.height, 'K=', [round(v, 2) for v in m.k])
    scan = node.last.get('/scan')
    if scan:
        rr = np.array(scan.ranges)
        print('/scan', scan.header.frame_id, len(rr), 'finite', int(np.isfinite(rr).sum()))
    s1, s2 = set(node.stamps[RGB]), set(node.stamps[DEPTH])
    print('RGB/depth 동일 시각 프레임:', len(s1 & s2), '/', len(s1), len(s2))
    br = CvBridge()
    if RGB in node.last:
        m = node.last[RGB]
        print('RGB', m.encoding, m.width, m.height, m.header.frame_id)
        cv2.imwrite(os.path.join(a.out, f'rgb_{a.tag}.jpg'), br.imgmsg_to_cv2(m, 'bgr8'),
                    [cv2.IMWRITE_JPEG_QUALITY, 88])
    if DEPTH in node.last:
        m = node.last[DEPTH]
        d = br.imgmsg_to_cv2(m, 'passthrough')
        ok = np.isfinite(d)
        print('depth', m.encoding, d.dtype, d.shape, m.header.frame_id, 'finite',
              f'{ok.mean():.3f}', 'inf', int(np.isinf(d).sum()), 'nan', int(np.isnan(d).sum()),
              'min/max', float(d[ok].min()), float(d[ok].max()))
        vis = np.where(ok, np.clip(d, 0, 8) / 8 * 255, 0).astype(np.uint8)
        vis = cv2.applyColorMap(255 - vis, cv2.COLORMAP_TURBO)
        vis[~ok] = 0
        cv2.imwrite(os.path.join(a.out, f'depth_{a.tag}.jpg'), vis,
                    [cv2.IMWRITE_JPEG_QUALITY, 88])
        for target in ('odom', 'base_link'):
            try:
                t = node.tf.lookup_transform(target, m.header.frame_id,
                                             Time.from_msg(m.header.stamp),
                                             rclpy.duration.Duration(seconds=0.0))
                q, p = t.transform.rotation, t.transform.translation
                fwd = np.array([2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x),
                                1 - 2 * (q.x ** 2 + q.y ** 2)])
                print(f'TF {target}: 위치=({p.x:.3f},{p.y:.3f},{p.z:.3f}) 광축={fwd.round(3)} '
                      f'아래로 {np.degrees(np.arcsin(-fwd[2])):.2f}도, '
                      f'좌우 {np.degrees(np.arctan2(fwd[1], fwd[0])):.2f}도')
            except Exception as e:  # noqa: BLE001
                print('TF 실패', target, e)


if __name__ == '__main__':
    main()
