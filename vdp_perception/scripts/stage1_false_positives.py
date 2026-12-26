#!/usr/bin/env python3
"""
1단계 보조: 로봇을 제자리에서 한 바퀴 돌리며 나온 검출을 모두 모은다. 월드를 가리지 않는다.

사용: 시뮬(예: gz_world:=husarion_office)과 perception.launch.py를 켠 뒤
      python3 scripts/stage1_false_positives.py --tag office
컵과 사람이 없는 월드라면 나온 검출이 모두 오검출이다. 그림을 보고 판단한다.
"""
import argparse
import json
import os
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=22.0)
    ap.add_argument('--rate', type=float, default=0.3)
    ap.add_argument('--tag', default='office')
    ap.add_argument('--out', default='docs/results/stage1')
    a = ap.parse_args()
    rclpy.init()
    n = Node('fp_check', parameter_overrides=[       # cmd_vel 시각은 시뮬 시간이어야 받아들여진다
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    br, images, dets, tracks = CvBridge(), {}, [], {}

    def key(s):
        return s.sec, s.nanosec

    def on_image(m):
        images[key(m.header.stamp)] = m
        while len(images) > 40:
            images.pop(next(iter(images)))

    hits, turned, views = [], [], []
    n.create_subscription(Odometry, '/odometry/filtered',
                          lambda m: turned.append(abs(m.twist.twist.angular.z)), 20)

    def on_det(m):
        dets.append(len(m.detections))
        img = images.get(key(m.header.stamp))
        if img is not None and len(dets) % 12 == 1:
            views.append(cv2.resize(br.imgmsg_to_cv2(img, 'bgr8'), (426, 240)))
        for d in m.detections:
            h, b = d.results[0].hypothesis, d.bbox
            hits.append((h.class_id, h.score))
            if img is not None and len(tiles) < 200:
                c = br.imgmsg_to_cv2(img, 'bgr8').copy()
                x, y = b.center.position.x, b.center.position.y
                p1 = (int(x - b.size_x / 2), int(y - b.size_y / 2))
                p2 = (int(x + b.size_x / 2), int(y + b.size_y / 2))
                cv2.rectangle(c, p1, p2, (0, 0, 255), 2)
                cv2.putText(c, f'{h.class_id} {h.score:.2f}', (p1[0], max(p1[1] - 6, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
                tiles.append(cv2.resize(c, (426, 240)))

    tiles = []
    n.create_subscription(Image, '/zed/zed_node/rgb/color/rect/image', on_image, 5)
    n.create_subscription(Detection2DArray, '/perception/detections_2d', on_det, 20)

    def on_tracks(m):
        for o in json.loads(m.data)['objects']:
            tracks[o['id']] = (o['class'], [round(v, 2) for v in o['position']])

    n.create_subscription(String, '/perception/tracked_objects_json', on_tracks, 20)
    pub = n.create_publisher(TwistStamped, '/cmd_vel', 5)
    end = time.monotonic() + a.seconds
    nxt = 0.0
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)
        if time.monotonic() > nxt:
            t = TwistStamped()
            t.header.stamp = n.get_clock().now().to_msg()
            t.twist.angular.z = a.rate
            pub.publish(t)
            nxt = time.monotonic() + 0.05
    total = np.degrees(np.mean(turned) * a.seconds) if turned else 0.0
    print(f'회전량 약 {total:.0f}도' + ('' if total > 300 else '  <- 한 바퀴를 못 돌았다. 결과 무효'))
    print(f'프레임 {len(dets)}, 검출이 있는 프레임 {sum(d > 0 for d in dets)}')
    for c in ('cup', 'person'):
        s = [v for k, v in hits if k == c]
        print(f'  {c}: {len(s)}개, 점수 최대 {max(s, default=0):.2f}')
    print('확정된 트랙:', tracks)
    if len(tiles) < 9:          # 검출이 적으면 어떤 장면을 봤는지라도 남긴다
        tiles += views
    if len(tiles) >= 9:
        pick = [tiles[i] for i in np.linspace(0, len(tiles) - 1, 9).astype(int)]
        cv2.imwrite(os.path.join(a.out, f'false_positives_{a.tag}.jpg'),
                    np.vstack([np.hstack(pick[i:i + 3]) for i in (0, 3, 6)]),
                    [cv2.IMWRITE_JPEG_QUALITY, 80])


if __name__ == '__main__':
    main()
