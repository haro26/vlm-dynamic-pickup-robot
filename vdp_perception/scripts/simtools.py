"""
평가 스크립트 공용 도구: Gazebo 정답 읽기, 모델 옮기기, 카메라 프레임 받기.

정답은 평가(와 mock_detector_node)에만 쓴다. 시스템 파이썬으로 실행한다
(가상환경의 protobuf가 gz 파이썬 바인딩과 충돌할 수 있다).
"""
import json
import math
import multiprocessing
import threading
import time

from cv_bridge import CvBridge
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
import rclpy.duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

WORLD = 'perception_test'
CAM_FRAME = 'zed_left_camera_frame_optical'
RGB = '/zed/zed_node/rgb/color/rect/image'
DEPTH = '/zed/zed_node/depth/depth_registered'
K = (448.13, 448.13, 640.0, 360.0)
PEDESTAL_H = 0.3
# 이름: (클래스, 몸통 반지름[m], 높이[m], 박스 반폭 x, y [m]). 메쉬에서 잰 값.
MODELS = {
    'cup_blue': ('cup', 0.063, 0.095, 0.063, 0.083),
    'cup_white': ('cup', 0.048, 0.115, 0.048, 0.066),
    'cup_kristen': ('cup', 0.045, 0.135, 0.045, 0.063),
    'cup_plastic': ('cup', 0.037, 0.130, 0.037, 0.037),
    'person_stand': ('person', 0.14, 1.91, 0.18, 0.27),
    'person_walk': ('person', 0.14, 1.90, 0.44, 0.27),
    'person_female': ('person', 0.135, 1.65, 0.28, 0.30),
}
PARK = {'cup_blue': (-6, 0, 0.3), 'cup_white': (-6, 0.5, 0.3), 'cup_kristen': (-6, 1, 0.3),
        'cup_plastic': (-6, 1.5, 0.3), 'person_stand': (-6, -1.5, 0), 'person_walk': (-6, -1, 0),
        'person_female': (-6, -2, 0), 'pedestal': (-6, 0, 0.15), 'desk': (-6, 3, 0.735),
        'occluder': (-6, -3, 1.0)}


def quat_to_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def make_T(p, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(*q)
    T[:3, 3] = p
    return T


def _set_pose_server(conn):
    """
    set_pose 요청 전용 프로세스.

    gz 파이썬 바인딩의 request()는 GIL을 쥔 채 기다린다. 같은 프로세스에 파이썬 구독
    콜백이 있으면 서로 기다리다 시간 초과가 난다. 그래서 구독이 없는 프로세스로 나눴다.
    """
    node = GzNode()
    while True:
        try:
            item = conn.recv()
        except EOFError:
            return
        name, x, y, z, yaw = item
        r = Pose()
        r.name = name
        r.position.x, r.position.y, r.position.z = x, y, z
        r.orientation.z, r.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        done = False
        for _ in range(3):
            ok, rep = node.request(f'/world/{WORLD}/set_pose', r, Pose, Boolean, 2000)
            if ok and rep.data:
                done = True
                break
        conn.send(done)


class SimWorld:
    """gz-transport로 정답 자세를 받고 모델을 옮긴다."""

    def __init__(self):
        ctx = multiprocessing.get_context('spawn')
        self.conn, child = ctx.Pipe()
        ctx.Process(target=_set_pose_server, args=(child,), daemon=True).start()
        self.req_lock = threading.Lock()
        self.node = GzNode()
        self.lock = threading.Lock()
        self.sim_time = 0.0
        self.poses = {}
        self.history = []        # (sim_time, {name: (x, y, z, yaw)})
        self.record = False
        self.pubs = {}
        self.node.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self._on_pose)
        t0 = time.time()
        while 'rosbot' not in self.poses and time.time() - t0 < 10:
            time.sleep(0.05)
        if 'rosbot' not in self.poses:
            raise RuntimeError('Gazebo 정답 토픽이 없다. scripts/run_sim.sh로 켰는지, '
                               'GZ_PARTITION이 같은지 확인')

    def _on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        d = {p.name: ((p.position.x, p.position.y, p.position.z),
                      (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
             for p in msg.pose if p.name == 'rosbot' or p.name in PARK}
        with self.lock:
            self.sim_time = t
            self.poses.update(d)
            if self.record:
                self.history.append((t, d))

    def pose(self, name):
        with self.lock:
            return self.poses[name]

    def set_pose(self, name, x, y, z=0.0, yaw=0.0):
        with self.req_lock:
            self.conn.send((name, float(x), float(y), float(z), float(yaw)))
            if not self.conn.recv():
                raise RuntimeError(f'set_pose 실패: {name}')

    def park(self, *names):
        for n in names or PARK:
            if n in self.poses:      # 월드에 없는 머그는 건너뛴다
                self.set_pose(n, *PARK[n])

    def set_velocity(self, name, vx=0.0, vy=0.0, wz=0.0):
        """모델 좌표계 기준 속도. VelocityControl 플러그인이 있는 사람 모델만."""
        topic = f'/model/{name}/cmd_vel'
        if topic not in self.pubs:
            self.pubs[topic] = self.node.advertise(topic, Twist)
            time.sleep(0.5)
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pubs[topic].publish(m)

    def place_cup(self, name, x, y, yaw=0.0, base=PEDESTAL_H):
        if base == PEDESTAL_H:
            self.set_pose('pedestal', x, y, PEDESTAL_H / 2)
        self.set_pose(name, x, y, base, yaw)


class RosSide(Node):
    """카메라 프레임과 TF를 받는다. 별도 스레드에서 spin 한다."""

    def __init__(self, name='sim_eval', rgb=True, depth=False):
        super().__init__(name, parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.bridge = CvBridge()
        self.frames = {}
        if rgb:
            self.create_subscription(Image, RGB, lambda m: self._img('rgb', m),
                                     QoSProfile(depth=2))
        if depth:
            self.create_subscription(Image, DEPTH, lambda m: self._img('depth', m),
                                     QoSProfile(depth=2))
        self.tf = Buffer(cache_time=rclpy.duration.Duration(seconds=60.0))
        self.listener = TransformListener(self.tf, self)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self)
        threading.Thread(target=self.ex.spin, daemon=True).start()

    def _img(self, key, msg):
        self.frames[key] = msg

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def wait_frame(self, key, after, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m = self.frames.get(key)
            if m is not None and self.stamp(m) > after:
                return m
            time.sleep(0.005)
        raise TimeoutError(f'{key} 프레임이 오지 않는다')

    def tf_mat(self, target, source, stamp=None, timeout=5.0):
        t0 = time.time()
        while True:
            try:
                t = self.tf.lookup_transform(target, source, stamp or Time()).transform
                return make_T((t.translation.x, t.translation.y, t.translation.z),
                              (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            except Exception:  # noqa: BLE001
                if time.time() - t0 > timeout:
                    raise
                time.sleep(0.02)


def gt_box(name, model_pose, T_world_cam, w=1280, h=720):
    """모델의 3D 경계 상자를 화면에 투영한 박스 (x1, y1, x2, y2). 화면 밖이면 None."""
    _, _, height, hx, hy = MODELS[name]
    T = make_T(*model_pose)
    c = np.array([[sx * hx, sy * hy, z, 1.0] for sx in (-1, 1) for sy in (-1, 1)
                  for z in (0, height)]).T
    p = np.linalg.inv(T_world_cam) @ T @ c
    if (p[2] < 0.05).any():
        return None
    u, v = K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3]
    b = [max(u.min(), 0), max(v.min(), 0), min(u.max(), w), min(v.max(), h)]
    return [float(i) for i in b] if b[2] - b[0] > 2 and b[3] - b[1] > 2 else None


class TrackListener:
    """/perception/tracked_objects_json을 모은다."""

    def __init__(self, ros):
        self.msgs = []          # (이미지 시각, 받은 벽시계 시각, 물체 목록)
        ros.create_subscription(String, '/perception/tracked_objects_json', self._on, 50)

    def _on(self, m):
        d = json.loads(m.data)
        self.msgs.append((d['stamp']['sec'] + d['stamp']['nanosec'] * 1e-9,
                          time.monotonic(), d['objects']))

    def rate(self):
        m = self.msgs
        return (len(m) - 1) / (m[-1][1] - m[0][1]) if len(m) > 1 else 0.0


def model_center(name, pose):
    """정답 기준점: 컵은 몸통 축 위 높이 절반, 사람은 몸통 축 위 높이 절반."""
    (x, y, z), _ = pose
    return np.array([x, y, z + MODELS[name][2] / 2])


def sleep_sim(sim, seconds):
    end = sim.sim_time + seconds
    t0 = time.time()
    while sim.sim_time < end and time.time() - t0 < seconds * 10 + 5:
        time.sleep(0.005)
