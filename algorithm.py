"""Reactive, LiDAR-only racing controller.

Disparity-extended "Follow the Gap" with a pure-pursuit steering law and a
look-ahead speed policy.  This module has NO ROS dependency (numpy only) so the
exact same code runs inside the ROS 2 node and inside the offline simulator.

Pipeline for every LiDAR scan (no map, no memory of the track):

    1. preprocess     clean NaN/inf, clip range, keep a forward field of view
    2. extend         "disparity extender": inflate every obstacle edge by the
                      robot half-width so free space already accounts for the
                      robot's own size
    3. smooth         moving average to suppress single-beam noise
    4. choose target  best point = far AND roughly ahead, taken as the centre of
                      the plateau of near-maximal range (not a raw arg-max)
    5. steer          pure pursuit: curvature = 2 sin(alpha) / lookahead
    6. speed          min( v_max, braking-distance limit, lateral-accel limit ),
                      accelerate gradually, brake immediately
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields

import numpy as np


@dataclass
class Params:
    # --- robot geometry -------------------------------------------------
    car_width: float = 0.50          # [m] physical width of the robot
    safety_margin: float = 0.15      # [m] extra clearance on each side
    wheelbase: float = 0.33          # [m] only used for Ackermann output
    max_curvature: float = 1.2       # [1/m] hardest turn the robot can make

    # --- LiDAR preprocessing -------------------------------------------
    max_range: float = 10.0          # [m] ranges are clipped to this value
    fov_deg: float = 200.0           # [deg] total forward field of view used
    smooth_window: int = 5           # [beams] moving-average window (odd)

    # --- gap / target selection ----------------------------------------
    disparity_thresh: float = 0.6    # [m] jump between neighbours = an edge
    plateau_ratio: float = 0.95      # beams within 95 % of best are "equally good"
    heading_penalty: float = 0.6     # [m/rad] mild preference for going straight

    # --- steering -------------------------------------------------------
    lookahead_min: float = 1.5       # [m]
    lookahead_max: float = 6.0       # [m]
    lookahead_gain: float = 0.35     # [s] look-ahead grows with speed: L = gain * v
    steer_smoothing: float = 0.75    # 0..1, weight of the new command

    # --- speed policy ---------------------------------------------------
    v_max: float = 5.0               # [m/s] target velocity when safe
    v_min: float = 1.2               # [m/s] never crawl slower than this
    brake_decel: float = 6.0         # [m/s^2] deceleration the policy assumes
    lat_accel: float = 8.0           # [m/s^2] allowed lateral acceleration
    stop_margin: float = 0.45        # [m] clearance we always keep in front
    max_accel: float = 4.0           # [m/s^2] speed ramp-up limit
    corridor_fov_deg: float = 160.0  # [deg] beams considered for clearance

    @classmethod
    def from_dict(cls, d: dict) -> "Params":
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in names})


@dataclass
class Command:
    curvature: float        # [1/m]  signed, + = turn left (counter-clockwise)
    speed: float            # [m/s]
    target_angle: float     # [rad]  direction the robot is aiming at
    target_range: float     # [m]    free distance in that direction
    clearance: float        # [m]    free distance along the swept corridor


class GapFollower:
    """Stateful controller (state = last curvature and last speed only)."""

    def __init__(self, params: Params | None = None):
        self.p = params or Params()
        self._kappa = 0.0
        self._v = self.p.v_min

    def reset(self) -> None:
        self._kappa = 0.0
        self._v = self.p.v_min

    # ------------------------------------------------------------------ #
    # 1. preprocessing
    # ------------------------------------------------------------------ #
    def _preprocess(self, ranges, angle_min, angle_inc):
        p = self.p
        r = np.asarray(ranges, dtype=float)
        # +inf = nothing within sensor range -> free; -inf = closer than the
        # sensor minimum -> treat as an obstacle; NaN = invalid -> free.
        r = np.nan_to_num(r, nan=p.max_range, posinf=p.max_range, neginf=0.0)
        r = np.clip(r, 0.0, p.max_range)
        ang = angle_min + angle_inc * np.arange(r.size)
        # wrap to (-pi, pi] so a 0..2pi scan also works
        ang = (ang + math.pi) % (2.0 * math.pi) - math.pi
        keep = np.abs(ang) <= math.radians(p.fov_deg) / 2.0
        order = np.argsort(ang[keep])
        return r[keep][order], ang[keep][order]

    # ------------------------------------------------------------------ #
    # 2. disparity extender  (accounts for the robot's own width)
    # ------------------------------------------------------------------ #
    def _extend(self, r, inc):
        p = self.p
        half = p.car_width / 2.0 + p.safety_margin
        out = r.copy()
        jumps = np.nonzero(np.abs(np.diff(r)) > p.disparity_thresh)[0]
        n_max = r.size
        for i in jumps:
            if r[i] < r[i + 1]:                     # near edge on the lower index
                near = max(r[i], 1e-3)
                n = min(int(math.ceil(math.atan2(half, near) / inc)), n_max)
                sl = slice(i + 1, min(i + 1 + n, r.size))
            else:                                   # near edge on the higher index
                near = max(r[i + 1], 1e-3)
                n = min(int(math.ceil(math.atan2(half, near) / inc)), n_max)
                sl = slice(max(i + 1 - n, 0), i + 1)
            out[sl] = np.minimum(out[sl], near)
        return out

    # ------------------------------------------------------------------ #
    # 4. target selection
    # ------------------------------------------------------------------ #
    def _choose_target(self, r_ext, ang):
        p = self.p
        k = max(int(p.smooth_window), 1)
        if k > 1:
            pad = k // 2
            padded = np.pad(r_ext, pad, mode="edge")
            r_s = np.convolve(padded, np.ones(k) / k, mode="valid")
        else:
            r_s = r_ext
        score = r_s - p.heading_penalty * np.abs(ang)
        best = int(np.argmax(score))
        # plateau: contiguous beams that are almost as good as the best one
        thr = score[best] - (1.0 - p.plateau_ratio) * max(r_s[best], 1e-6)
        lo = best
        while lo > 0 and score[lo - 1] >= thr:
            lo -= 1
        hi = best
        while hi < score.size - 1 and score[hi + 1] >= thr:
            hi += 1
        target = (lo + hi) // 2
        return target, r_s

    # ------------------------------------------------------------------ #
    # 6. clearance along the swept corridor of the robot
    # ------------------------------------------------------------------ #
    def _corridor_clearance(self, r_raw, ang, heading):
        p = self.p
        half = p.car_width / 2.0 + p.safety_margin
        phi = ang - heading
        inside = np.abs(phi) <= math.radians(p.corridor_fov_deg) / 2.0
        lateral = r_raw * np.abs(np.sin(phi))
        forward = r_raw * np.cos(phi)
        hit = inside & (lateral < half) & (forward > 0.0)
        if not np.any(hit):
            return p.max_range
        return float(np.min(forward[hit]))

    # ------------------------------------------------------------------ #
    # main entry point
    # ------------------------------------------------------------------ #
    def step(self, ranges, angle_min, angle_inc, dt) -> Command:
        p = self.p
        r_raw, ang = self._preprocess(ranges, angle_min, angle_inc)
        if r_raw.size < 3:                       # no usable data -> stop safely
            self._v = 0.0
            return Command(0.0, 0.0, 0.0, 0.0, 0.0)

        inc = abs(angle_inc)
        r_ext = self._extend(r_raw, inc)
        target, r_s = self._choose_target(r_ext, ang)

        alpha = float(ang[target])
        t_range = float(r_s[target])

        # ---- steering: pure pursuit toward the chosen point -------------
        ld = min(p.lookahead_gain * self._v, t_range)
        ld = min(max(ld, p.lookahead_min), p.lookahead_max)
        kappa = 2.0 * math.sin(alpha) / ld
        kappa = max(-p.max_curvature, min(p.max_curvature, kappa))
        self._kappa += p.steer_smoothing * (kappa - self._kappa)
        kappa = self._kappa

        # ---- speed: how fast can we go and still stop / not slide? ------
        clearance = self._corridor_clearance(r_raw, ang, alpha)
        free = max(clearance - p.stop_margin, 0.0)
        v_brake = math.sqrt(2.0 * p.brake_decel * free)
        v_curve = math.sqrt(p.lat_accel / max(abs(kappa), 1e-3))
        v_goal = max(min(p.v_max, v_brake, v_curve), p.v_min)

        if v_goal < self._v:                     # brake immediately
            self._v = v_goal
        else:                                    # accelerate gradually
            self._v = min(v_goal, self._v + p.max_accel * max(dt, 0.0))

        return Command(kappa, self._v, alpha, t_range, clearance)
