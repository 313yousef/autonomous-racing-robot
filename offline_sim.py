#!/usr/bin/env python3
"""Offline 2D validation of the controller (NOT Gazebo).

Builds closed tracks (walls = centre-line +/- half width), ray-casts a LiDAR,
integrates a kinematic robot and drives it with the SAME GapFollower class used
by the ROS node.  Ground-truth pose is used ONLY to count laps / detect crashes
for evaluation - the controller only ever sees the LiDAR ranges.

usage: python3 sim/offline_sim.py [--laps 3] [--plot out.png]
"""
import argparse
import math
import os
import sys

import numpy as np
from scipy.interpolate import CubicSpline

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from racing_gap_follower.algorithm import GapFollower, Params  # noqa: E402


# ----------------------------------------------------------------------------
class Track:
    def __init__(self, ctrl_pts, width_fn, n=1200):
        pts = np.asarray(ctrl_pts, float)
        closed = np.vstack([pts, pts[:1]])
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(closed, axis=0).T))]
        cs = CubicSpline(d, closed, bc_type="periodic")
        s = np.linspace(0, d[-1], n, endpoint=False)
        self.c = cs(s)
        t = cs(s, 1)
        t /= np.hypot(t[:, 0], t[:, 1])[:, None]
        self.nrm = np.c_[-t[:, 1], t[:, 0]]
        self.ds = np.hypot(*np.diff(np.vstack([self.c, self.c[:1]]), axis=0).T)
        self.s = np.r_[0, np.cumsum(self.ds)][:-1]
        self.length = float(self.ds.sum())
        self.w = width_fn(self.s / self.length)
        self.left = self.c + self.nrm * (self.w / 2)[:, None]
        self.right = self.c - self.nrm * (self.w / 2)[:, None]
        self.tan = t
        # curvature radius (diagnostic)
        d1 = cs(s, 1)
        d2 = cs(s, 2)
        k = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / (
            np.hypot(d1[:, 0], d1[:, 1]) ** 3 + 1e-12)
        self.min_radius = 1.0 / max(k.max(), 1e-9)
        # wall segments
        segs = []
        for poly in (self.left, self.right):
            q = np.roll(poly, -1, axis=0)
            segs.append(np.c_[poly, q])
        self.segs = np.vstack(segs)
        self.mid = (self.segs[:, :2] + self.segs[:, 2:]) / 2

    def nearest(self, p):
        i = int(np.argmin(np.hypot(*(self.c - p).T)))
        return i

    def lateral(self, p):
        i = self.nearest(p)
        return float(np.dot(p - self.c[i], self.nrm[i])), i


def raycast(track, pos, yaw, angles, max_range):
    near = np.hypot(*(track.mid - pos).T) < max_range + 3.0
    sg = track.segs[near]
    if len(sg) == 0:
        return np.full(len(angles), np.inf)
    d = np.c_[np.cos(yaw + angles), np.sin(yaw + angles)]            # R,2
    p = sg[:, :2]
    e = sg[:, 2:] - sg[:, :2]                                        # M,2
    pm = p - pos                                                     # M,2
    cross_de = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    cross_pe = pm[None, :, 0] * e[None, :, 1] - pm[None, :, 1] * e[None, :, 0]
    cross_pd = pm[None, :, 0] * d[:, None, 1] - pm[None, :, 1] * d[:, None, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = cross_pe / cross_de
        u = cross_pd / cross_de
    ok = (np.abs(cross_de) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf)
    r = t.min(axis=1)
    r[r > max_range] = np.inf
    return r


def footprint(pos, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for fx in np.linspace(-length / 2, length / 2, 5):
        for fy in (-width / 2, width / 2):
            pts.append((fx, fy))
    for fy in np.linspace(-width / 2, width / 2, 3):
        for fx in (-length / 2, length / 2):
            pts.append((fx, fy))
    pts = np.array(pts)
    R = np.array([[c, -s], [s, c]])
    return pts @ R.T + pos


# ----------------------------------------------------------------------------
def run(track, params, laps=3, n_beams=720, fov_deg=360.0, rate=40.0,
        car_len=0.6, seed=0, t_max=400.0, start_idx=None, heading_noise_deg=15,
        accel_up=4.0, accel_dn=9.0, kappa_rate=12.0, trace=None):
    rng = np.random.default_rng(seed)
    ctrl = GapFollower(params)
    i0 = int(rng.integers(len(track.c))) if start_idx is None else start_idx
    pos = track.c[i0].copy() + track.nrm[i0] * rng.uniform(-0.2, 0.2) * track.w[i0]
    yaw = math.atan2(track.tan[i0][1], track.tan[i0][0]) + math.radians(
        rng.uniform(-heading_noise_deg, heading_noise_deg))
    half_fov = math.radians(fov_deg) / 2
    angles = np.linspace(-half_fov, half_fov, n_beams, endpoint=fov_deg < 359.9)
    inc = angles[1] - angles[0]
    dt = 1.0 / rate
    v, kappa = params.v_min, 0.0
    prog, last_i, t = 0.0, i0, 0.0
    v_hist, a_lat_max, min_clear = [], 0.0, 1e9
    crashed = False
    while t < t_max:
        ranges = raycast(track, pos, yaw, angles, params.max_range + 2)
        cmd = ctrl.step(ranges, angles[0], inc, dt)
        # actuator limits
        v_t = cmd.speed
        v += max(-accel_dn * dt, min(accel_up * dt, v_t - v))
        kappa += max(-kappa_rate * dt, min(kappa_rate * dt, cmd.curvature - kappa))
        yaw += v * kappa * dt
        pos = pos + v * dt * np.array([math.cos(yaw), math.sin(yaw)])
        t += dt
        # --- evaluation only (ground truth) ---
        fp = footprint(pos, yaw, car_len, params.car_width)
        dist = np.hypot(fp[:, None, 0] - track.c[None, :, 0], fp[:, None, 1] - track.c[None, :, 1])
        j = dist.argmin(axis=1)
        lat = np.einsum("ij,ij->i", fp - track.c[j], track.nrm[j])
        clear = float(np.min(track.w[j] / 2 - np.abs(lat)))
        min_clear = min(min_clear, clear)
        if trace is not None:
            trace.append((t, float(lat[0]), v, kappa, cmd.target_angle, cmd.target_range, cmd.clearance, int(j[0]), clear))
        if clear <= 0:
            crashed = True
            break
        i = track.nearest(pos)
        di = i - last_i
        n = len(track.c)
        if di > n // 2:
            di -= n
        elif di < -n // 2:
            di += n
        prog += di * track.length / n
        # robust progress: signed arc length of step
        last_i = i
        v_hist.append(v)
        a_lat_max = max(a_lat_max, v * v * abs(kappa))
        if prog >= laps * track.length:
            break
    done = (not crashed) and prog >= laps * track.length - 1e-6
    return dict(done=done, crashed=crashed, time=t, laps=prog / track.length,
                v_mean=float(np.mean(v_hist)) if v_hist else 0.0,
                v_max=float(np.max(v_hist)) if v_hist else 0.0,
                a_lat=a_lat_max, min_clear=min_clear, pos=pos)


# ----------------------------------------------------------------------------
IMG_PTS = [(870, 770), (1050, 772), (1200, 770), (1330, 745), (1410, 680), (1415, 560),
           (1415, 380), (1410, 200), (1385, 110), (1320, 60), (1200, 62), (1050, 68),
           (900, 70), (800, 100), (775, 160), (785, 230), (870, 265), (990, 275),
           (1080, 320), (1130, 410), (1125, 500), (1070, 580), (960, 625), (850, 625),
           (780, 590), (680, 490), (560, 370), (430, 240), (320, 130), (220, 70),
           (130, 70), (70, 130), (55, 250), (65, 370), (95, 480), (140, 580),
           (210, 660), (310, 710), (430, 725), (560, 735), (650, 765), (760, 775)]


def picture_track(width=3.2, vary=0.6, scale=0.04):
    pts = [(x * scale, -y * scale) for x, y in IMG_PTS]
    return Track(pts, lambda u: width + vary * np.sin(2 * np.pi * 3 * u))


def random_track(seed, base=28.0, width=3.0, vary=0.5):
    rng = np.random.default_rng(seed)
    for _ in range(200):
        th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        r = base * (1 + sum(rng.uniform(0.05, 0.22) / k * np.cos(k * th + rng.uniform(0, 6.28))
                            for k in (2, 3, 4, 5)))
        pts = np.c_[r * np.cos(th), r * np.sin(th)]
        ph = rng.uniform(0, 6.28)
        tr = Track(pts, lambda u: width + vary * np.sin(2 * np.pi * 2 * u + ph))
        if tr.min_radius > width / 2 + 1.2:
            return tr
    raise RuntimeError("no valid track")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--randoms", type=int, default=5)
    ap.add_argument("--width", type=float, default=3.2)
    ap.add_argument("--car-width", type=float, default=0.5)
    ap.add_argument("--beams", type=int, default=720)
    ap.add_argument("--fov", type=float, default=360.0)
    a = ap.parse_args()
    params = Params(car_width=a.car_width)
    tracks = [("picture-like", picture_track(a.width))]
    tracks += [(f"random-{s}", random_track(s, width=a.width)) for s in range(a.randoms)]
    ok = tot = 0
    print(f"{'track':14s} {'len[m]':>7s} {'Rmin':>5s} {'seed':>4s} {'result':>8s} "
          f"{'laps':>5s} {'t[s]':>6s} {'v̄':>5s} {'vmax':>5s} {'clear[m]':>8s}")
    for name, tr in tracks:
        for sd in range(a.seeds):
            r = run(tr, params, laps=a.laps, n_beams=a.beams, fov_deg=a.fov, seed=sd)
            tot += 1
            ok += r["done"]
            print(f"{name:14s} {tr.length:7.1f} {tr.min_radius:5.1f} {sd:4d} "
                  f"{'OK' if r['done'] else 'CRASH':>8s} {r['laps']:5.2f} {r['time']:6.1f} "
                  f"{r['v_mean']:5.2f} {r['v_max']:5.2f} {r['min_clear']:8.2f}")
    print(f"\n{ok}/{tot} runs completed {a.laps} laps without touching a wall")


if __name__ == "__main__":
    main()
