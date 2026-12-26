"""
핀홀 투영과 좌표변환. ROS와 무관하다.

카메라 좌표는 광학 좌표계(x 오른쪽, y 아래, z 앞)를 쓴다.
"""
import numpy as np


def pixel_ray(u, v, fx, fy, cx, cy):
    """화소 (u, v)를 지나는 방향 벡터. z 성분이 1이라 깊이를 곱하면 3D 점이 된다."""
    return np.array([(u - cx) / fx, (v - cy) / fy, 1.0])


def back_project(u, v, depth, fx, fy, cx, cy):
    """화소와 깊이(광축 방향 거리, m)를 카메라 좌표 3D 점으로 바꾼다."""
    return pixel_ray(u, v, fx, fy, cx, cy) * depth


def project(p, fx, fy, cx, cy):
    """카메라 좌표 3D 점을 화소로 투영한다. 카메라 뒤쪽 점이면 None."""
    if p[2] <= 1e-6:
        return None
    return np.array([fx * p[0] / p[2] + cx, fy * p[1] / p[2] + cy])


def push_along_ray(p, distance):
    """시선 방향으로 distance(m)만큼 더 들어간 점. 표면점에서 물체 중심을 추정할 때 쓴다."""
    n = np.linalg.norm(p)
    return p if n < 1e-9 else p * (1.0 + distance / n)


def quat_to_mat(x, y, z, w):
    """쿼터니언(x, y, z, w)을 회전행렬로 바꾼다."""
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform_point(p, translation, quaternion):
    """p를 회전한 뒤 평행이동한다 (tf의 target <- source 변환)."""
    return quat_to_mat(*quaternion) @ np.asarray(p) + np.asarray(translation)


def rotation_angle(q1, q2):
    """두 쿼터니언(x, y, z, w) 사이의 회전각(rad)."""
    return 2.0 * np.arccos(np.clip(abs(np.dot(q1, q2)), 0.0, 1.0))
