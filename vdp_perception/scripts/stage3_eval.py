#!/usr/bin/env python3
"""
3단계 평가: 추적 ID와 속도를 정답과 비교한다.

사용: python3 scripts/stage3_eval.py --test rotate|walk|occlusion|drive [--trials 3]
      (시뮬과 perception.launch.py가 켜져 있어야 한다)
  rotate    로봇만 제자리에서 좌우로 회전, 컵과 사람 정지
  walk      로봇 정지, 사람이 0.8m/s로 이동 (가로, 대각선, 다가오기)
  occlusion 사람이 가림판 뒤를 지나간다
  drive     로봇이 0.3m/s로 주행(직진, 좌회전, 우회전)하는 동안 사람이 가로로 이동
"""
import argparse
import csv
import json
import math
import os

from geometry_msgs.msg import TwistStamped
import matplotlib
import numpy as np
import rclpy
from rclpy.time import Time
from simtools import make_T, MODELS, RosSide, SimWorld, sleep_sim, TrackListener
from vision_msgs.msg import Detection2DArray

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402, I100

SPEED = 0.8
SETTLE = 1.0        # 움직이기 시작한 뒤 이 시간(초)은 속도 평가에서 뺀다


class Bench:
    def __init__(self):
        self.sim, self.ros = SimWorld(), RosSide('stage3_eval', rgb=False)
        self.tl = TrackListener(self.ros)
        self.cmd = self.ros.create_publisher(TwistStamped, '/cmd_vel', 5)
        self.ros.tf_mat('odom', 'base_link')
        self.dets = []
        self.span = (0.0, 0.0)
        self.ros.create_subscription(Detection2DArray, '/perception/detections_2d',
                                     self._on_det, 50)

    def _on_det(self, m):
        self.dets.append((RosSide.stamp(m), [
            [d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
             d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y]
            for d in m.detections]))

    def drive(self, seconds, vx=0.0, wz=0.0):
        end = self.sim.sim_time + seconds
        while self.sim.sim_time < end:
            m = TwistStamped()
            m.header.stamp = self.ros.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            m.twist.linear.x, m.twist.angular.z = float(vx), float(wz)
            self.cmd.publish(m)
            sleep_sim(self.sim, 0.04)

    def start(self):
        with self.sim.lock:
            self.sim.history = []
            self.sim.record = True
        self.t_start = self.sim.sim_time
        return self.t_start

    def stop(self):
        t = self.sim.sim_time
        sleep_sim(self.sim, 0.4)           # 처리 중이던 프레임까지 받는다
        self.sim.record = False
        self.span = (self.t_start, t)
        return t

    def ground_truth(self, name):
        h = [(t, *d[name][0], *d[name][1]) for t, d in self.sim.history if name in d]
        return np.array(h)

    def frames(self, name, t0, t1):
        """프레임마다 정답과 가장 가까운 같은 클래스 트랙. 출력(odom)을 world로 옮겨 비교한다."""
        gt, rb = self.ground_truth(name), self.ground_truth('rosbot')
        rows = []
        for t, _, objs in list(self.tl.msgs):
            if not t0 <= t <= t1:
                continue
            g = np.array([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2)])
            w = 0.15                       # 앞뒤 0.15초 차분으로 정답 속도
            gv = np.array([np.interp(t + w, gt[:, 0], gt[:, i]) -
                           np.interp(t - w, gt[:, 0], gt[:, i]) for i in (1, 2)]) / (
                min(t + w, gt[-1, 0]) - max(t - w, gt[0, 0]))
            i = np.argmin(abs(rb[:, 0] - t))
            T_wb = make_T(rb[i, 1:4], rb[i, 4:8])
            T_ob = self.ros.tf_mat('odom', 'base_link',
                                   Time(nanoseconds=int(t * 1e9)))
            T_wo = T_wb @ np.linalg.inv(T_ob)
            odom_err = float(np.linalg.norm(T_ob[:2, 3] - T_wb[:2, 3]))
            best = None
            for o in objs:
                if o['class'] != MODELS[name][0]:
                    continue
                p = (T_wo @ np.append(o['position'], 1.0))[:2]
                v = (T_wo[:3, :3] @ np.array(o['velocity']))[:2]
                e = float(np.linalg.norm(p - g))
                if e < 1.0 and (best is None or e < best['err']):
                    best = {'id': o['id'], 'err': e, 'speed': float(np.linalg.norm(v)),
                            'v': v, 'p': p, 'since': o['since_seen']}
            rows.append({'t': t, 'gt': g, 'gt_v': gv, 'odom_err': odom_err, 'trk': best})
        return rows


def ids(rows):
    seen = []
    for r in rows:
        if r['trk'] and r['trk']['id'] not in seen:
            seen.append(r['trk']['id'])
    return seen


def speed_dir(rows):
    """정답 속도가 있는 프레임의 (속도 크기 상대 오차, 방향 오차[도])."""
    es, ed = [], []
    for r in rows:
        if r['trk'] is None or np.linalg.norm(r['gt_v']) < 0.3:
            continue
        v, g = r['trk']['v'], r['gt_v']
        es.append(abs(np.linalg.norm(v) - np.linalg.norm(g)) / np.linalg.norm(g))
        c = v @ g / (np.linalg.norm(v) * np.linalg.norm(g) + 1e-9)
        ed.append(math.degrees(math.acos(np.clip(c, -1, 1))))
    return np.array(es), np.array(ed)


def test_rotate(b, k):
    b.sim.park()
    b.sim.place_cup('cup_blue', 1.2, -0.25, 0.5 + k)
    b.sim.set_pose('person_stand', 3.0, 0.9, 0, 3.14)
    sleep_sim(b.sim, 2.0)
    t0 = b.start()
    for sec, wz in ((1.0, 0.5), (2.0, -0.5), (2.0, 0.5), (1.0, -0.5)):
        b.drive(sec, wz=wz)
    t1 = b.stop()
    b.drive(0.3)
    out = {}
    for n in ('cup_blue', 'person_stand'):
        r = b.frames(n, t0, t1)
        s = np.array([x['trk']['speed'] for x in r if x['trk']])
        pe = np.array([x['trk']['err'] for x in r if x['trk']])
        out[n] = {'frames': len(r), 'tracked': len(s), 'speed_mean': s.mean(),
                  'speed_p95': np.percentile(s, 95), 'speed_max': s.max(), 'ids': ids(r),
                  'pos_err_mean': pe.mean(), 'odom_err_max': max(x['odom_err'] for x in r)}
        out[n]['pass'] = bool(s.max() <= 0.1 and len(ids(r)) == 1)
        out[n]['rows'] = r
    return out


PATHS = [('lateral', (3.0, -1.8), 90), ('diagonal', (4.5, -1.5), 125),
         ('approach', (5.0, 0.6), 180)]


def test_walk(b, k):
    name, (x, y), deg = PATHS[k % len(PATHS)]
    b.sim.park()
    yaw = math.radians(deg)
    b.sim.set_pose('person_walk', x, y, 0, yaw)
    sleep_sim(b.sim, 1.0)
    t0 = b.start()
    b.sim.set_velocity('person_walk', vx=SPEED)
    sleep_sim(b.sim, 4.2)
    t1 = b.stop()
    b.sim.set_velocity('person_walk')
    r = b.frames('person_walk', t0 + SETTLE, t1)
    es, ed = speed_dir(r)
    return {name: {'frames': len(r), 'tracked': len(es), 'speed_err_mean': es.mean(),
                   'speed_err_max': es.max(), 'dir_err_mean': ed.mean(), 'dir_err_max': ed.max(),
                   'gt_speed': float(np.mean([np.linalg.norm(x['gt_v']) for x in r])),
                   'ids': ids(r), 'pass': bool(es.mean() <= 0.25 and ed.mean() <= 20),
                   'rows': b.frames('person_walk', t0, t1)}}


def test_occlusion(b, k):
    b.sim.park()
    sgn = 1 if k % 2 == 0 else -1
    b.sim.set_pose('occluder', 1.7, 0.0, 1.0)
    b.sim.set_pose('person_walk', 3.2, -2.0 * sgn, 0, math.radians(90) * sgn)
    sleep_sim(b.sim, 1.0)
    t0 = b.start()
    b.sim.set_velocity('person_walk', vx=SPEED)
    sleep_sim(b.sim, 5.2)
    t1 = b.stop()
    b.sim.set_velocity('person_walk')
    r = b.frames('person_walk', t0, t1)
    seen = [x['t'] for x in r if x['trk'] and x['trk']['since'] == 0]
    gaps = np.diff(seen)
    i = int(np.argmax(gaps))
    before = [x['trk']['id'] for x in r if x['trk'] and x['t'] <= seen[i]]
    after = [x['trk']['id'] for x in r if x['trk'] and x['t'] >= seen[i + 1]
             and x['trk']['since'] == 0]
    return {'person_walk': {'frames': len(r), 'hidden_s': float(gaps[i]), 'id_before': before[-1],
                            'id_after': after[-1], 'ids': ids(r),
                            'pass': before[-1] == after[-1] and len(ids(r)) == 1, 'rows': r}}


def test_drive(b, k):
    b.sim.park()
    b.drive(0.2)
    T = make_T(*b.sim.pose('rosbot'))
    yaw = math.atan2(T[1, 0], T[0, 0])
    p = (T @ np.array([3.5, -1.6, 0, 1]))[:2]
    b.sim.set_pose('person_walk', p[0], p[1], 0, yaw + math.pi / 2)
    sleep_sim(b.sim, 1.0)
    t0 = b.start()
    b.sim.set_velocity('person_walk', vx=SPEED)
    wz = (0.0, 0.25, -0.25)[k % 3]
    b.drive(4.0, vx=0.3, wz=wz)
    t1 = b.stop()
    b.sim.set_velocity('person_walk')
    r = b.frames('person_walk', t0 + SETTLE, t1)
    es, ed = speed_dir(r)
    pe = np.array([x['trk']['err'] for x in r if x['trk']])
    b.drive(4.0, vx=-0.3, wz=-wz)                  # 제자리로
    b.drive(0.3)
    return {'person_walk': {'turn_rad_s': wz, 'frames': len(r), 'tracked': len(es),
                            'speed_err_mean': es.mean(), 'speed_err_max': es.max(),
                            'dir_err_mean': ed.mean(),
                            'dir_err_max': ed.max(), 'pos_err_mean': pe.mean(),
                            'pos_err_max': pe.max(), 'ids': ids(r),
                            'odom_err_max': max(x['odom_err'] for x in r), 'pass': None,
                            'rows': r}}


def plot(path, test):
    """프레임 CSV로 그래프를 그린다. 실선 = 추정, 회색 점선 = 정답."""
    rows = list(csv.DictReader(open(path)))
    trials = sorted({r['trial'] for r in rows})
    colors = {'cup_blue': 'tab:green'}
    fig, axes = plt.subplots(len(trials), 2, figsize=(11, 2.6 * len(trials)), squeeze=False)

    def col(rs, k):
        return np.array([float(r[k]) if r[k] else np.nan for r in rs])

    for ax, k in zip(axes, trials):
        for name in dict.fromkeys(r['object'] for r in rows if r['trial'] == k):
            rs = [r for r in rows if r['trial'] == k and r['object'] == name]
            c, t = colors.get(name, 'tab:orange'), col(rs, 't')
            t = t - t[0]
            ax[0].plot(t, np.hypot(col(rs, 'gt_vx'), col(rs, 'gt_vy')), '--', color='gray')
            ax[0].plot(t, np.hypot(col(rs, 'vx'), col(rs, 'vy')), '.-', ms=4, color=c,
                       label=f'{name} estimate')
            ax[1].plot(col(rs, 'gt_y'), col(rs, 'gt_x'), '--o' if test == 'rotate' else '--',
                       color='gray', ms=5, label='ground truth')
            ax[1].plot(col(rs, 'y'), col(rs, 'x'), '.', ms=4, color=c, label=f'{name} estimate')
        if test == 'rotate':
            ax[0].axhline(0.1, color='red', lw=0.8, label='limit 0.1')
        ax[0].set(ylabel='speed [m/s]', ylim=(0, 0.3 if test == 'rotate' else 1.4))
        ax[1].set(ylabel='x [m]', xlim=(2.2, -2.2), ylim=(0, 5.5))
        ax[0].legend(fontsize=7)
        ax[1].legend(fontsize=7)
    axes[-1][0].set(xlabel='time [s]')
    axes[-1][1].set(xlabel='y [m] (left is +)')
    fig.suptitle(f'stage 3: {test} (gray dashed = ground truth)')
    fig.tight_layout()
    fig.savefig(path.replace('_frames.csv', '.png'), dpi=90)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--test', required=True, choices=['rotate', 'walk', 'occlusion', 'drive'])
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--out', default='docs/results/stage3')
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    b = Bench()
    fn = {'rotate': test_rotate, 'walk': test_walk, 'occlusion': test_occlusion,
          'drive': test_drive}[a.test]
    frames_csv, ok, log = [], [], []
    for k in range(a.trials):
        res = fn(b, k)
        log.append({'dets': [d for d in b.dets if b.span[0] <= d[0] <= b.span[1]],
                    'ids_3d': {MODELS.get(n, ('person',))[0]: s['ids'] for n, s in res.items()}})
        for name, s in res.items():
            rows = s.pop('rows')
            print(json.dumps({'test': a.test, 'trial': k, 'object': name, **s},
                             default=lambda v: round(float(v), 3) if isinstance(v, np.floating)
                             else v if not isinstance(v, np.ndarray) else v.tolist()), flush=True)
            ok.append(s['pass'])
            for r in rows:
                tr = r['trk']
                frames_csv.append([k, name, f"{r['t']:.3f}", tr['id'] if tr else '',
                                   *(f'{x:.3f}' for x in (*r['gt'], *r['gt_v'])),
                                   *((f'{x:.3f}' for x in (*tr['p'], *tr['v'], tr['since']))
                                     if tr else [''] * 5), f"{r['odom_err']:.4f}"])
    with open(os.path.join(a.out, f'{a.test}{a.tag}_frames.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(['trial', 'object', 't', 'id', 'gt_x', 'gt_y', 'gt_vx', 'gt_vy', 'x', 'y',
                    'vx', 'vy', 'since_seen', 'odom_err'])
        w.writerows(frames_csv)
    plot(os.path.join(a.out, f'{a.test}{a.tag}_frames.csv'), a.test)
    os.makedirs('/tmp/vdp_eval/stage3', exist_ok=True)     # stage3_compare_bytetrack.py용
    with open(f'/tmp/vdp_eval/stage3/{a.test}{a.tag}.json', 'w') as f:
        json.dump(log, f)
    b.sim.park()
    if None not in ok:
        print('판정:', '통과' if all(ok) else '미달', f'({sum(ok)}/{len(ok)})', flush=True)


if __name__ == '__main__':
    main()
    os._exit(0)
