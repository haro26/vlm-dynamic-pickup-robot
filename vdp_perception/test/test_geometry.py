import numpy as np
from vdp_perception.geometry import (back_project, project, push_along_ray, rotation_angle,
                                     transform_point)

K = (448.13, 448.13, 640.0, 360.0)


def test_center_pixel_is_on_axis():
    assert np.allclose(back_project(640, 360, 2.0, *K), [0, 0, 2])


def test_known_offset():
    # fx만큼 오른쪽 화소 = 45도 방향
    assert np.allclose(back_project(640 + 448.13, 360, 3.0, *K), [3, 0, 3])


def test_project_back_project_roundtrip():
    p = np.array([0.4, -0.2, 1.7])
    u, v = project(p, *K)
    assert np.allclose(back_project(u, v, p[2], *K), p)
    assert project(np.array([0, 0, -1.0]), *K) is None


def test_push_along_ray():
    p = np.array([0.0, 3.0, 4.0])
    q = push_along_ray(p, 0.5)
    assert np.isclose(np.linalg.norm(q), 5.5)
    assert np.allclose(np.cross(p, q), 0)


def test_optical_to_base_transform():
    # 광학 좌표계 z(앞) -> 로봇 x(앞), x(오른쪽) -> -y, y(아래) -> -z
    q = (-0.5, 0.5, -0.5, 0.5)
    got = transform_point([0.1, 0.2, 2.0], (0.0, 0.0, 0.4), q)
    assert np.allclose(got, [2.0, -0.1, 0.2])


def test_rotation_angle():
    a = (0.0, 0.0, 0.0, 1.0)
    b = (0.0, 0.0, np.sin(0.15), np.cos(0.15))
    assert np.isclose(rotation_angle(a, b), 0.3)
    assert np.isclose(rotation_angle(a, tuple(-v for v in b)), 0.3)
