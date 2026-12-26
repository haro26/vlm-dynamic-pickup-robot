import numpy as np
from vdp_perception.kalman import ConstantVelocityKF


def run(vel, n=60, sigma=0.03, accel=0.5, jitter=0.0, seed=0):
    rng = np.random.default_rng(seed)
    p0, t, kf, vs = np.array([1.0, 2.0, 0.5]), 0.0, None, []
    for _ in range(n):
        dt = 0.12 + rng.uniform(-jitter, jitter)
        t += dt
        z = p0 + np.array(vel) * t + rng.normal(0, sigma, 3)
        if kf is None:
            kf = ConstantVelocityKF(z, sigma, accel)
        else:
            kf.predict(dt)
            kf.update(z, sigma)
        vs.append(kf.velocity)
    return kf, np.array(vs), p0 + np.array(vel) * t


def test_converges_to_constant_velocity():
    kf, vs, p = run((0.8, -0.3, 0.0))
    assert np.linalg.norm(vs[-20:].mean(0) - [0.8, -0.3, 0.0]) < 0.05
    assert np.linalg.norm(kf.position - p) < 0.08


def test_irregular_dt():
    _, vs, _ = run((0.8, 0, 0), jitter=0.08)
    assert abs(vs[-20:, 0].mean() - 0.8) < 0.05


def test_stationary_speed_small():
    _, vs, _ = run((0, 0, 0), accel=0.2)
    assert np.linalg.norm(vs[-20:, :2], axis=1).mean() < 0.1


def test_covariance_grows_when_only_predicting():
    kf, _, _ = run((0, 0, 0))
    before = np.trace(kf.P)
    kf.predict(1.0)
    assert np.trace(kf.P) > before
    assert np.allclose(kf.P, kf.P.T)
