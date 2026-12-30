#!/usr/bin/env python3
"""
컵(1m)과 걷는 사람(약 3m)을 세워 두고 /perception/debug_image 한 장을 저장한다.

사용: python3 scripts/save_debug_image.py [출력.jpg]
"""
import os
import sys
import time

import cv2
import rclpy
from sensor_msgs.msg import Image
from simtools import RosSide, SimWorld, sleep_sim


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'docs/results/stage3/debug_image.jpg'
    rclpy.init()
    sim, ros = SimWorld(), RosSide('save_debug', rgb=False)
    got = []
    ros.create_subscription(Image, '/perception/debug_image', lambda m: got.append(m), 2)
    sim.park()
    sim.place_cup('cup_blue', 0.95, -0.2, 0.8)
    sim.set_pose('person_walk', 3.0, -0.9, 0, 1.5708)
    sleep_sim(sim, 1.5)
    sim.set_velocity('person_walk', vx=0.8)
    sleep_sim(sim, 2.2)
    n, t0 = len(got), time.time()
    while len(got) <= n and time.time() - t0 < 5:
        time.sleep(0.05)
    sim.set_velocity('person_walk')
    if not got:
        sys.exit('debug_image가 오지 않는다')
    cv2.imwrite(out, ros.bridge.imgmsg_to_cv2(got[-1], 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 88])
    sim.park()
    print('저장', out, flush=True)


if __name__ == '__main__':
    main()
    os._exit(0)
