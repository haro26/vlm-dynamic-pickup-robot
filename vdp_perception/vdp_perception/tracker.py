"""
3D 거리 기반 다중 물체 추적. ROS와 무관하다.

트랙 상태
  tentative : 새로 생김. confirm_hits번 잡히면 confirmed가 된다. 그 전에는 내보내지 않는다.
  confirmed : 이번 프레임에 잡혔거나, 놓친 지 hold_time 이내(예측 위치로 계속 내보냄).
  lost      : hold_time 넘게 못 봄. 내보내지 않지만 같은 ID로 되살아날 수 있다.
  삭제       : delete_time 넘게 못 봄 (tentative는 tentative_time).
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

from .kalman import ConstantVelocityKF


@dataclass
class Measurement:
    """3D 측정 하나. distance는 카메라까지의 거리(측정 잡음 크기를 정할 때 쓴다)."""

    cls: str
    score: float
    position: np.ndarray
    distance: float
    box: tuple = None
    size: tuple = (0.1, 0.1, 0.1)
    view_dir: tuple = (1.0, 0.0)     # 카메라에서 물체로 가는 수평 방향 (추적 좌표계)
    cam_rate: float = 0.0            # 카메라 회전 각속도 크기 (rad/s)


@dataclass
class TrackerParams:
    """추적 파라미터. dict 항목은 클래스별 값."""

    confirm_hits: int = 3
    tentative_time: float = 0.6
    hold_time: float = 0.5
    delete_time: float = 3.0
    gate: dict = field(default_factory=lambda: {'cup': 0.3, 'person': 0.8})
    gate_growth: float = 0.5
    accel_sigma: dict = field(default_factory=lambda: {'cup': 0.2, 'person': 0.4})
    meas_sigma: float = 0.03
    meas_sigma_per_m: float = 0.01
    rotation_sigma: float = 0.18
    init_speed_sigma: dict = field(default_factory=lambda: {'cup': 0.1, 'person': 1.0})

    def measurement_cov(self, m):
        """
        측정 공분산. 거리에 따라 커지고, 카메라가 돌 때는 옆 방향이 더 커진다.

        회전 중에는 TF의 방위각이 실제보다 늦어 물체가 옆으로 움직인 것처럼 보인다.
        그 크기가 (각속도 x 거리)에 비례하므로 rotation_sigma(초)를 곱해 불확실도에 더한다.
        """
        R = np.eye(3) * (self.meas_sigma + self.meas_sigma_per_m * m.distance) ** 2
        side = np.array([-m.view_dir[1], m.view_dir[0], 0.0])
        return R + np.outer(side, side) * (self.rotation_sigma * m.cam_rate * m.distance) ** 2


class Track:
    """추적 중인 물체 하나."""

    def __init__(self, tid, m, stamp, p):
        self.id, self.cls, self.score = tid, m.cls, m.score
        self.box, self.size = m.box, m.size
        self.first_seen = self.last_seen = self.stamp = stamp
        self.hits = 1
        self.confirmed = p.confirm_hits <= 1
        self.kf = ConstantVelocityKF(m.position, p.measurement_cov(m),
                                     p.accel_sigma[m.cls], p.init_speed_sigma[m.cls])

    def update(self, m, stamp, p):
        self.kf.update(m.position, p.measurement_cov(m))
        self.score, self.box, self.size = m.score, m.box, m.size
        self.last_seen = stamp
        self.hits += 1
        self.confirmed = self.confirmed or self.hits >= p.confirm_hits


class Tracker3D:
    """step()을 프레임마다 부른다. stamp는 이미지가 찍힌 시각(초)."""

    def __init__(self, params=None):
        self.p = params or TrackerParams()
        self.tracks = []
        self.next_id = 1
        self.stamp = None

    def step(self, measurements, stamp):
        """측정으로 트랙을 갱신하고 내보낼 트랙 목록을 돌려준다."""
        if self.stamp is not None and stamp < self.stamp:
            if self.stamp - stamp < 1.0:
                return self.active()        # 늦게 온 프레임은 무시
            self.tracks = []                # 시계가 크게 되돌아감 = 시뮬 재시작
        self.stamp = stamp
        for t in self.tracks:
            t.kf.predict(stamp - t.stamp)
            t.stamp = stamp
        # 확정된 트랙이 먼저 고른다. 임시 트랙이 확정 트랙의 측정을 뺏지 못하게 한다.
        free = list(range(len(measurements)))
        for group in ([t for t in self.tracks if t.confirmed],
                      [t for t in self.tracks if not t.confirmed]):
            free = self._match(group, measurements, free, stamp)
        for i in free:
            m = measurements[i]
            if m.cls in self.p.gate:
                self.tracks.append(Track(self.next_id, m, stamp, self.p))
                self.next_id += 1
        self.tracks = [t for t in self.tracks if stamp - t.last_seen <= (
            self.p.delete_time if t.confirmed else self.p.tentative_time)]
        return self.active()

    def _match(self, tracks, meas, free, stamp):
        if not tracks or not free:
            return free
        big = 1e6
        cost = np.full((len(tracks), len(free)), big)
        for a, t in enumerate(tracks):
            gate = self.p.gate[t.cls] + self.p.gate_growth * (stamp - t.last_seen)
            for b, i in enumerate(free):
                if meas[i].cls == t.cls:
                    d = np.linalg.norm(meas[i].position[:2] - t.kf.x[:2])
                    if d < gate:
                        cost[a, b] = d
        used = set()
        for a, b in zip(*linear_sum_assignment(cost)):
            if cost[a, b] < big:
                tracks[a].update(meas[free[b]], stamp, self.p)
                used.add(free[b])
        return [i for i in free if i not in used]

    def active(self):
        """내보낼 트랙: 확정됐고 놓친 지 hold_time 이내."""
        return [t for t in self.tracks
                if t.confirmed and self.stamp - t.last_seen <= self.p.hold_time]
