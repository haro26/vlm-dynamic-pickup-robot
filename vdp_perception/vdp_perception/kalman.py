"""등속 모델 3D 칼만 필터. ROS와 무관하다."""
import numpy as np


def _cov(r):
    return np.eye(3) * r ** 2 if np.isscalar(r) else np.asarray(r, float)


class ConstantVelocityKF:
    """상태 = [x, y, z, vx, vy, vz]. dt는 호출할 때마다 실제 시각 차이를 넘긴다."""

    def __init__(self, z, r, accel_sigma, init_speed_sigma=1.0):
        self.x = np.concatenate([np.asarray(z, float), np.zeros(3)])
        self.P = np.eye(6) * init_speed_sigma ** 2
        self.P[:3, :3] = _cov(r)
        self.q = accel_sigma ** 2

    @property
    def position(self):
        return self.x[:3].copy()

    @property
    def velocity(self):
        return self.x[3:].copy()

    def _model(self, dt):
        F, Q, eye = np.eye(6), np.zeros((6, 6)), np.eye(3)
        F[:3, 3:] = eye * dt
        Q[:3, :3] = eye * dt ** 4 / 4
        Q[:3, 3:] = Q[3:, :3] = eye * dt ** 3 / 2
        Q[3:, 3:] = eye * dt ** 2
        return F, Q * self.q

    def predict(self, dt):
        if dt <= 0:
            return
        F, Q = self._model(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def predicted_position(self, dt):
        """상태를 바꾸지 않고 dt초 뒤 위치만 계산한다."""
        return self.x[:3] + self.x[3:] * dt

    def update(self, z, r):
        """측정 위치 z(m)로 보정한다. r은 표준편차(m) 또는 3x3 공분산."""
        R = _cov(r)
        S = self.P[:3, :3] + R
        K = self.P[:, :3] @ np.linalg.inv(S)
        self.x = self.x + K @ (np.asarray(z) - self.x[:3])
        A = np.eye(6)
        A[:, :3] -= K
        self.P = A @ self.P @ A.T + K @ R @ K.T      # Joseph 형태: 수치적으로 안정
