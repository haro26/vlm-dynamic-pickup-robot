"""RGB 영상에서 컵과 사람을 찾아 /perception/detections_2d로 내보낸다."""
from collections import OrderedDict
import json
import threading
import time

from .venv_path import use_venv

use_venv()      # numpy, cv2를 import 하기 전에 불러야 한다

import cv2  # noqa: E402, I100
from cv_bridge import CvBridge  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from vision_msgs.msg import Detection2DArray  # noqa: E402

from .detectors import create_detector  # noqa: E402
from .publishers import (to_detection2d_array, TOPIC_DEBUG_IMAGE,  # noqa: E402
                         TOPIC_DETECTIONS_2D, TOPIC_TRACKED_JSON)

BGR = {'cup': (60, 220, 60), 'person': (30, 120, 255)}


class DetectorNode(Node):
    """콜백은 최신 프레임만 바꿔 놓고, 추론은 별도 스레드가 한다. 밀린 프레임은 버려진다."""

    def __init__(self):
        super().__init__('detector_node')
        g = self.declare_parameter
        topic = g('image_topic', '/zed/zed_node/rgb/color/rect/image').value
        self.period = 1.0 / g('max_rate', 10.0).value
        args = {
            'model': g('model', 'yolo26n').value, 'backend': g('backend', 'onnx').value,
            'imgsz': g('imgsz', 1280).value, 'conf': g('confidence.person', 0.3).value,
            'class_conf': {'cup': g('confidence.cup', 0.1).value},
            'iou': g('nms_iou', 0.5).value, 'threads': g('threads', 4).value}
        self.get_logger().info(f'모델 준비 중: {args}')
        self.detector = create_detector(**args)
        self.bridge = CvBridge()
        self.cond = threading.Condition()
        self.latest = None
        self.running = True
        self.debug_frames = OrderedDict()
        self.count, self.busy, self.t_report = 0, 0.0, time.monotonic()
        self.pub = self.create_publisher(Detection2DArray, TOPIC_DETECTIONS_2D, 10)
        self.pub_debug = self.create_publisher(Image, TOPIC_DEBUG_IMAGE, 2)
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE if g('image_reliable', True).value
                         else ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, topic, self.on_image, qos)
        self.create_subscription(String, TOPIC_TRACKED_JSON, self.on_tracks, 10)
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info(f'준비 완료. {topic} 기다리는 중')

    def on_image(self, msg):
        with self.cond:
            self.latest = msg
            self.cond.notify()

    def loop(self):
        while self.running:
            with self.cond:
                while self.latest is None and self.running:
                    self.cond.wait(0.5)
                msg, self.latest = self.latest, None
            if not self.running or msg is None:
                return
            t0 = time.monotonic()
            try:
                img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                self.pub.publish(to_detection2d_array(msg.header, self.detector(img)))
            except Exception as e:  # noqa: BLE001
                if not rclpy.ok():
                    return
                self.get_logger().error(f'추론 실패: {e}', throttle_duration_sec=5.0)
                continue
            if self.pub_debug.get_subscription_count():
                self.debug_frames[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = (
                    msg.header, img)
                while len(self.debug_frames) > 10:
                    self.debug_frames.popitem(last=False)
            now = time.monotonic()
            self.count += 1
            self.busy += now - t0
            if now - self.t_report > 10.0:
                self.get_logger().info(
                    f'{self.count / (now - self.t_report):.1f}Hz, '
                    f'프레임당 {self.busy / self.count * 1e3:.0f}ms')
                self.count, self.busy, self.t_report = 0, 0.0, now
            time.sleep(max(0.0, self.period - (now - t0)))

    def on_tracks(self, msg):
        """추적 결과가 오면 같은 시각의 프레임에 박스와 ID를 그린다."""
        if not self.debug_frames:
            return
        data = json.loads(msg.data)
        frame = self.debug_frames.pop((data['stamp']['sec'], data['stamp']['nanosec']), None)
        if frame is None or not self.pub_debug.get_subscription_count():
            return
        header, img = frame
        img = img.copy()
        for o in data['objects']:
            if not o['box']:
                continue
            x1, y1, x2, y2 = (int(v) for v in o['box'])
            stale = o['since_seen'] > 0
            color = (160, 160, 160) if stale else BGR.get(o['class'], (255, 255, 255))
            x, y, z = o['position']
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 1 if stale else 2)
            for i, text in enumerate((f"{o['class']} #{o['id']} {o['score']:.2f}",
                                      f"({x:.2f},{y:.2f},{z:.2f}) {o['speed']:.2f}m/s")):
                cv2.putText(img, text, (x1, max(y1 - 24 + 17 * i, 14 + 17 * i)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = header
        self.pub_debug.publish(out)

    def stop(self):
        with self.cond:
            self.running = False
            self.cond.notify()
        self.thread.join(timeout=2.0)


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
