import numpy as np
from vdp_perception.tracker import Measurement, Tracker3D, TrackerParams

DT = 0.1


def m(cls, x, y, z=0.5):
    return Measurement(cls, 0.9, np.array([x, y, z], float), 2.0)


def feed(tr, frames, t0=0.0):
    out = []
    for i, f in enumerate(frames):
        out.append(tr.step(f, t0 + i * DT))
    return out


def test_confirm_after_n_hits():
    out = feed(Tracker3D(TrackerParams(confirm_hits=3)), [[m('cup', 1, 0)]] * 3)
    assert [len(o) for o in out] == [0, 0, 1]


def test_single_false_positive_never_published():
    tr = Tracker3D()
    out = feed(tr, [[m('cup', 1, 0)]] + [[]] * 10)
    assert all(not o for o in out)
    assert not tr.tracks


def test_hold_then_hide_then_delete():
    tr = Tracker3D(TrackerParams(hold_time=0.35, delete_time=1.05))
    feed(tr, [[m('cup', 1, 0)]] * 5)
    out = feed(tr, [[]] * 12, t0=0.5)
    assert [len(o) for o in out[:3]] == [1, 1, 1]
    assert len(out[4]) == 0 and len(tr.tracks) == 0


def test_same_id_after_one_second_occlusion():
    tr = Tracker3D()
    walk = [[m('person', 3, -1 + 0.8 * DT * i)] for i in range(40)]
    walk[15:26] = [[]] * 11
    out = feed(tr, walk)
    assert out[14][0].id == out[-1][0].id
    assert out[20] == []
    assert np.allclose(out[-1][0].kf.velocity[:2], [0, 0.8], atol=0.1)


def test_two_people_crossing_classes_and_ids():
    tr = Tracker3D()
    frames = [[m('person', 3, 0), m('person', 3, 2), m('cup', 3, 0.05)] for _ in range(6)]
    frames += [[m('cup', 3, 0.05), m('person', 3, 2), m('person', 3, 0)] for _ in range(6)]
    out = feed(tr, frames)
    ids = [{(t.id, t.cls, round(float(t.kf.x[1]))) for t in o} for o in (out[5], out[-1])]
    assert ids[0] == ids[1] and len(ids[0]) == 3


def test_clock_reset_clears_tracks():
    tr = Tracker3D()
    feed(tr, [[m('cup', 1, 0)]] * 5, t0=100.0)
    tr.step([], 1.0)
    assert not tr.tracks


def test_measurement_cov_grows_sideways_when_rotating():
    p = TrackerParams()
    a = m('person', 3, 0)
    still = p.measurement_cov(a)
    a.cam_rate = 0.6
    turning = p.measurement_cov(a)
    assert np.isclose(turning[0, 0], still[0, 0])       # 시선 방향은 그대로
    assert turning[1, 1] > 2 * still[1, 1]              # 옆 방향만 커진다
