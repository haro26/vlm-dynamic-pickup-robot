"""
2D 박스와 depth로 3D 위치를 구하고, target_frame에서 추적해 속도까지 낸다.

내보내는 위치는 물체 중심 추정점이다. 박스 가운데 화소의 시선에서 표면까지의 깊이를 구하고,
시선 방향으로 center_offset(대략 물체 반지름)만큼 더 들어간 점이다.
"""
from collections import deque
import time

from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3DArray
from visualization_msgs.msg import MarkerArray

from . import publishers as out
from .depth import box_depth
from .geometry import back_project, push_along_ray, rotation_angle, transform_point
from .tracker import Measurement, Tracker3D, TrackerParams

CLASSES = ('cup', 'person')


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class TrackerNode(Node):
    """검출이 오면 대기열에 넣고, 짝이 되는 depth와 TF가 준비되면 처리한다."""

    def __init__(self):
        super().__init__('tracker_node')

        def g(name, default):
            return self.declare_parameter(name, default).value

        def per_class(name, cup, person):
            return {'cup': g(name + '.cup', cup), 'person': g(name + '.person', person)}

        self.target = g('target_frame', 'odom')
        self.slop = g('sync_slop', 0.05)
        self.wait = g('wait_timeout', 0.5)
        self.depth_args = {
            'center_ratio': g('depth.center_ratio', 0.4),
            'min_depth': g('depth.min', 0.3), 'max_depth': g('depth.max', 20.0),
            'min_pixels': g('depth.min_pixels', 8),
            'min_valid_ratio': g('depth.min_valid_ratio', 0.2),
            'gap': g('depth.cluster_gap', 0.2),
            'min_cluster_ratio': g('depth.min_cluster_ratio', 0.25)}
        self.offset = per_class('center_offset', 0.045, 0.12)
        self.tracker = Tracker3D(TrackerParams(
            confirm_hits=g('track.confirm_hits', 3),
            tentative_time=g('track.tentative_time', 0.6),
            hold_time=g('track.hold_time', 0.5),
            delete_time=g('track.delete_time', 3.0),
            gate=per_class('track.gate', 0.3, 0.8),
            gate_growth=g('track.gate_growth', 0.5),
            accel_sigma=per_class('track.accel_sigma', 0.2, 0.4),
            meas_sigma=g('track.meas_sigma', 0.03),
            meas_sigma_per_m=g('track.meas_sigma_per_m', 0.01),
            rotation_sigma=g('track.rotation_sigma', 0.18),
            init_speed_sigma=per_class('track.init_speed_sigma', 0.1, 1.0)))

        self.bridge = CvBridge()
        self.depths = deque(maxlen=45)
        self.pending = deque(maxlen=10)
        self.info = {}
        self.aligned = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        q = qos_profile_sensor_data
        # depth 한 장이 3.7MB라 BEST_EFFORT로 받으면 대부분 유실된다 (docs/DECISIONS.md)
        q_depth = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE
                             if g('image_reliable', True) else ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, g('depth_topic', '/zed/zed_node/depth/depth_registered'),
                                 lambda m: self.depths.append(m), q_depth)
        for key, topic in (('rgb', '/zed/zed_node/rgb/color/rect/camera_info'),
                           ('depth', '/zed/zed_node/depth/camera_info')):
            self.create_subscription(CameraInfo, g(f'{key}_info_topic', topic),
                                     lambda m, k=key: self.info.__setitem__(k, m), q)
        self.create_subscription(Detection2DArray, out.TOPIC_DETECTIONS_2D, self.on_det, 10)
        self.pub_3d = self.create_publisher(Detection3DArray, out.TOPIC_TRACKED, 10)
        self.pub_json = self.create_publisher(String, out.TOPIC_TRACKED_JSON, 10)
        self.pub_markers = self.create_publisher(MarkerArray, out.TOPIC_MARKERS, 10)
        # 실제 시간 타이머. 시뮬 시간을 쓰면 시뮬이 느릴 때 대기열 처리도 같이 느려진다.
        self.create_timer(0.01, self.process, clock=rclpy.clock.Clock())
        self.get_logger().info(f'target_frame={self.target}')

    def warn(self, text):
        self.get_logger().warning(text, throttle_duration_sec=2.0)

    def on_det(self, msg):
        self.pending.append((time.monotonic(), msg))

    def check_alignment(self):
        """depth가 RGB와 같은 화소 격자인지 확인한다. 다르면 결과를 내지 않는다."""
        if len(self.info) < 2:
            return False
        a, b = self.info['rgb'], self.info['depth']
        ok = ((a.width, a.height, a.header.frame_id) == (b.width, b.height, b.header.frame_id)
              and np.allclose(a.k, b.k, atol=0.5))
        if ok != self.aligned:
            self.aligned = ok
            if ok:
                self.get_logger().info('RGB와 depth 정렬 확인됨 (크기, 내부 파라미터, 프레임 동일)')
            else:
                self.get_logger().error('RGB와 depth의 camera_info가 다르다. 정렬된 depth가 필요하다')
        return ok

    def process(self):
        while self.pending:
            arrived, msg = self.pending[0]
            late = time.monotonic() - arrived > self.wait
            t = sec(msg.header.stamp)
            cam = msg.header.frame_id
            if not self.check_alignment():
                reason = 'camera_info 없음 또는 정렬 불일치'
            else:
                depth = min(self.depths, key=lambda d: abs(sec(d.header.stamp) - t), default=None)
                dt = abs(sec(depth.header.stamp) - t) if depth else float('inf')
                newer = bool(self.depths) and sec(self.depths[-1].header.stamp) > t
                if dt > self.slop or (dt > 1e-6 and not newer):
                    reason = f'시각이 맞는 depth 없음 (차이 {dt:.3f}s)'
                    late = late or newer     # 더 새 depth가 왔으면 기다려도 오지 않는다
                else:
                    try:
                        tr = self.tf.lookup_transform(self.target, cam,
                                                      Time.from_msg(msg.header.stamp)).transform
                        self.pending.popleft()
                        self.handle_frame(msg, depth, tr)
                        continue
                    except TransformException as e:
                        reason = f'TF 없음: {e}'
            if not late:
                return                      # 조금 더 기다린다
            self.pending.popleft()
            self.warn(f'프레임 버림: {reason}')

    def camera_rate(self, cam, stamp, quat, dt=0.1):
        """촬영 시각 직전 dt초 동안의 카메라 회전 각속도 크기(rad/s). TF가 없으면 0."""
        try:
            r = self.tf.lookup_transform(
                self.target, cam, Time.from_msg(stamp) - Duration(seconds=dt)).transform.rotation
        except TransformException:
            return 0.0
        return rotation_angle(quat, (r.x, r.y, r.z, r.w)) / dt

    def handle_frame(self, msg, depth_msg, tr):
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        if depth.dtype == np.uint16:         # 실제 카메라의 16UC1(mm) 설정 대비
            depth = depth.astype(np.float32) / 1000.0
        k = self.info['rgb'].k
        cam = (k[0], k[4], k[2], k[5])
        trans = (tr.translation.x, tr.translation.y, tr.translation.z)
        quat = (tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)
        rate = self.camera_rate(msg.header.frame_id, msg.header.stamp, quat)
        meas = []
        for d in msg.detections:
            cls, score, box = out.from_detection2d(d)
            if cls not in CLASSES:
                continue
            z = box_depth(depth, box, **self.depth_args)
            if z is None:
                continue
            u, v = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            p = push_along_ray(back_project(u, v, z, *cam), self.offset[cls])
            w = (box[2] - box[0]) * z / cam[0]
            h = (box[3] - box[1]) * z / cam[1]
            q = transform_point(p, trans, quat)
            view = q[:2] - trans[:2]
            meas.append(Measurement(cls, score, q, float(np.linalg.norm(p)), box, (w, w, h),
                                    tuple(view / (np.linalg.norm(view) + 1e-9)), rate))
        tracks = self.tracker.step(meas, sec(msg.header.stamp))
        header = Header(stamp=msg.header.stamp, frame_id=self.target)
        self.pub_3d.publish(out.to_detection3d_array(header, tracks))
        self.pub_json.publish(out.to_json(header, tracks))
        if self.pub_markers.get_subscription_count():
            self.pub_markers.publish(out.to_markers(header, tracks))


def main():
    rclpy.init()
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
