# -*- coding: utf-8 -*-
"""
phase2/road.py  --  road geometry for the Phase-2 platoon (curved / real roads). numpy only.

RoadPath is a planar line resampled at a fixed arc-length step ds, with
    heading psi(s), curvature kappa(s), pose(s), projection of any point onto the line
    (arc length s + signed lateral offset, + = left), parallel offsets (lanes),
    a curvature-limited speed profile, and 3-D ribbon meshes (OBJ) for the road surface/markings.

Built-in roads are composed from straight / arc / clothoid pieces. Real road design joins straights
and arcs with clothoids (curvature grows linearly), so curvature never jumps; the same is done here.
"""
from __future__ import annotations

import math
import os
import numpy as np

# --------------------------------------------------------------------------------- helpers

def _cumlen(xy):
    d = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    return np.concatenate([[0.0], np.cumsum(d)])


def _dedupe(xy, eps=1e-4):
    keep = [0]
    for i in range(1, len(xy)):
        if math.hypot(xy[i, 0] - xy[keep[-1], 0], xy[i, 1] - xy[keep[-1], 1]) > eps:
            keep.append(i)
    return xy[keep]


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _gauss_smooth(xy, sigma_pts, closed):
    """Gaussian smoothing of a uniformly sampled polyline along its index (endpoints kept)."""
    if sigma_pts <= 0.5 or len(xy) < 5:
        return xy
    r = int(3 * sigma_pts)
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma_pts) ** 2)
    k /= k.sum()
    out = np.empty_like(xy)
    for c in range(2):
        v = xy[:, c]
        if closed:
            vp = np.concatenate([v[-r:], v, v[:r]])
        else:                                   # odd reflection keeps the end point and its tangent
            vp = np.concatenate([2 * v[0] - v[r:0:-1], v, 2 * v[-1] - v[-2:-r - 2:-1]])
        out[:, c] = np.convolve(vp, k, mode="valid")
    if not closed:
        out[0], out[-1] = xy[0], xy[-1]
    return out


def _resample(xy, ds, closed):
    xy = _dedupe(np.asarray(xy, float))
    if closed and math.hypot(*(xy[-1] - xy[0])) > 1e-6:
        xy = np.vstack([xy, xy[:1]])
    s = _cumlen(xy)
    L = float(s[-1])
    if L <= 0:
        raise ValueError("road has zero length")
    if closed:
        n = max(8, int(round(L / ds)))
        si = np.arange(n) * (L / n)
    else:
        n = max(2, int(round(L / ds)) + 1)
        si = np.linspace(0.0, L, n)
    return np.c_[np.interp(si, s, xy[:, 0]), np.interp(si, s, xy[:, 1])], L


# --------------------------------------------------------------------------------- RoadPath

class RoadPath:
    """Uniformly resampled planar path (the reference line of a road or a lane centre line)."""

    def __init__(self, xy, ds=0.5, closed=False, name="road", smooth_m=0.0, lane_width=3.5,
                 lanes_left=1, lanes_right=1, traffic="right", speed_limit=None, source="builtin", meta=None):
        xy = np.asarray(xy, float)
        if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 2:
            raise ValueError("road needs at least 2 points (N x 2)")
        self.closed = bool(closed)
        self.name, self.source = name, source
        self.lane_width = float(lane_width)
        self.lanes_left, self.lanes_right = int(lanes_left), int(lanes_right)
        self.traffic = traffic
        self.speed_limit = speed_limit
        self.meta = dict(meta or {})
        pts, L = _resample(xy, ds, self.closed)
        if smooth_m and smooth_m > 0:
            pts = _gauss_smooth(pts, smooth_m / ds, self.closed)
            pts, L = _resample(pts if not self.closed else pts, ds, self.closed)
        self.xy = pts
        self.n = len(pts)
        self.length = float(L)
        self.ds = self.length / (self.n if self.closed else (self.n - 1))
        self.s = np.arange(self.n) * self.ds
        x, y = pts[:, 0], pts[:, 1]
        if self.closed:
            dx, dy = np.roll(x, -1) - np.roll(x, 1), np.roll(y, -1) - np.roll(y, 1)
        else:
            dx, dy = np.gradient(x), np.gradient(y)
        self.psi = np.arctan2(dy, dx)
        if self.closed:
            dpsi = np.array([_wrap(a) for a in (np.roll(self.psi, -1) - np.roll(self.psi, 1))])
            k = dpsi / (2 * self.ds)
        else:
            k = np.gradient(np.unwrap(self.psi), self.ds)
        w = max(1, int(round(2.0 / self.ds)))          # light 2 m smoothing of the curvature
        if w > 1:
            ker = np.ones(2 * w + 1) / (2 * w + 1)
            kp = np.concatenate([k[-w:], k, k[:w]]) if self.closed else np.pad(k, w, mode="edge")
            k = np.convolve(kp, ker, mode="valid")
        self.kappa = k
        self._psi_u = np.unwrap(self.psi)

    # ---------------------------------------------------------------- queries
    def _frac(self, s):
        """Segment (i, j) containing s and the interpolation weight w in [0, 1]."""
        if self.closed:
            s = s % self.length
            f = s / self.ds
            i = int(math.floor(f)) % self.n
            return i, (i + 1) % self.n, f - math.floor(f)
        s = min(max(s, 0.0), self.length)
        f = s / self.ds
        i = min(int(math.floor(f)), self.n - 2)
        return i, i + 1, min(1.0, f - i)

    def pose(self, s):
        """(x, y, heading) at arc length s (clamped for open roads, wrapped for closed ones)."""
        i, j, w = self._frac(s)
        x = (1 - w) * self.xy[i, 0] + w * self.xy[j, 0]
        y = (1 - w) * self.xy[i, 1] + w * self.xy[j, 1]
        a = self.psi[i]
        return float(x), float(y), float(_wrap(a + w * _wrap(self.psi[j] - a)))

    def curvature(self, s):
        i, j, w = self._frac(s)
        return float((1 - w) * self.kappa[i] + w * self.kappa[j])

    def max_abs_curvature(self, s0, s1):
        """max |kappa| over [s0, s1] (used for speed preview)."""
        if s1 < s0:
            s0, s1 = s1, s0
        if self.closed:
            idx = (np.arange(int(s0 / self.ds), int(s1 / self.ds) + 2)) % self.n
        else:
            a = max(0, int(s0 / self.ds))
            b = min(self.n, int(s1 / self.ds) + 2)
            idx = np.arange(a, max(a + 1, b))
            idx = idx[idx < self.n]
        return float(np.max(np.abs(self.kappa[idx]))) if len(idx) else 0.0

    def project(self, x, y, s_hint=None, window=40.0):
        """Nearest point on the path -> (s, lateral offset; + = left of the direction of travel)."""
        if s_hint is None:
            idx = np.arange(self.n)
        else:
            i0 = int(round((s_hint % self.length if self.closed else s_hint) / self.ds))
            k = max(3, int(window / self.ds))
            idx = np.arange(i0 - k, i0 + k + 1)
            idx = idx % self.n if self.closed else np.unique(np.clip(idx, 0, self.n - 1))
        d2 = (self.xy[idx, 0] - x) ** 2 + (self.xy[idx, 1] - y) ** 2
        j = int(idx[int(np.argmin(d2))])
        best = None
        for a, b in ((j - 1, j), (j, j + 1)):
            if self.closed:
                a %= self.n
                b %= self.n
            elif a < 0 or b >= self.n:
                continue
            P, Q = self.xy[a], self.xy[b]
            seg = Q - P
            L2 = float(seg @ seg)
            t = 0.0 if L2 <= 0 else min(1.0, max(0.0, float((np.array([x, y]) - P) @ seg) / L2))
            q = P + t * seg
            dd = (x - q[0]) ** 2 + (y - q[1]) ** 2
            if best is None or dd < best[0]:
                sa = a * self.ds + t * self.ds
                lat = (seg[0] * (y - q[1]) - seg[1] * (x - q[0])) / math.sqrt(L2) if L2 > 0 else 0.0
                best = (dd, sa, lat)
        if best is None:
            return float(j * self.ds), 0.0
        s = best[1] % self.length if self.closed else best[1]
        return float(s), float(best[2])

    def offset(self, d, name=None):
        """Parallel line at lateral offset d (+ = left). Used for lane centre lines."""
        n = np.c_[-np.sin(self.psi), np.cos(self.psi)]
        pts = self.xy + d * n
        return RoadPath(pts, ds=self.ds, closed=self.closed, name=name or f"{self.name}@{d:+.2f}m",
                        lane_width=self.lane_width, lanes_left=self.lanes_left, lanes_right=self.lanes_right,
                        traffic=self.traffic, speed_limit=self.speed_limit, source=self.source, meta=self.meta)

    def drive_line(self, lane=1):
        """Centre of the driving lane: lane 1 = first lane on the traffic side (right for RHT, left for LHT)."""
        side = -1.0 if self.traffic == "right" else 1.0
        return self.offset(side * (lane - 0.5) * self.lane_width, name=f"{self.name} (lane {lane}, {self.traffic}-hand)")

    def speed_profile(self, v_max, a_lat=2.0, a_dec=1.5, a_acc=1.0, v_min=2.0):
        """Speed limit v(s) from curvature (v^2 * kappa <= a_lat) with braking/acceleration preview."""
        v = np.sqrt(a_lat / np.maximum(np.abs(self.kappa), 1e-6))
        v = np.clip(v, v_min, v_max)
        if self.speed_limit:
            v = np.minimum(v, float(self.speed_limit))
        reps = 2 if self.closed else 1
        for _ in range(reps):                           # backward pass: be slow enough BEFORE the curve
            for i in range(self.n - 2, -1, -1) if not self.closed else range(self.n - 1, -1, -1):
                nxt = (i + 1) % self.n
                v[i] = min(v[i], math.sqrt(v[nxt] ** 2 + 2 * a_dec * self.ds))
        for _ in range(reps):                           # forward pass: limited acceleration out of it
            for i in range(1, self.n) if not self.closed else range(self.n):
                prv = (i - 1) % self.n
                v[i] = min(v[i], math.sqrt(v[prv] ** 2 + 2 * a_acc * self.ds))
        return v

    def bbox(self, margin=0.0):
        lo = self.xy.min(axis=0) - margin
        hi = self.xy.max(axis=0) + margin
        return float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1])

    def self_clearance(self, min_sep_s=None):
        """Smallest distance between two path points that are far apart along s (overlap check)."""
        step = max(1, int(round(2.0 / self.ds)))
        P = self.xy[::step]
        sP = self.s[::step]
        sep = min_sep_s if min_sep_s is not None else 60.0
        best = float("inf")
        for i in range(len(P)):
            d = np.hypot(P[:, 0] - P[i, 0], P[:, 1] - P[i, 1])
            ds = np.abs(sP - sP[i])
            if self.closed:
                ds = np.minimum(ds, self.length - ds)
            m = d[ds > sep]
            if len(m):
                best = min(best, float(m.min()))
        return best

    def summary(self):
        k = np.abs(self.kappa)
        rmin = 1.0 / k.max() if k.max() > 1e-9 else float("inf")
        turn = float(np.sum(np.abs(np.diff(self._psi_u))))
        return {"name": self.name, "source": self.source, "length_m": round(self.length, 1),
                "closed": self.closed, "min_radius_m": round(float(rmin), 1), "total_turning_deg": round(float(math.degrees(turn)), 1),
                "lanes": f"{self.lanes_left}+{self.lanes_right}", "traffic": self.traffic}

    # ---------------------------------------------------------------- 3-D meshes (OBJ)
    def ribbon_obj(self, filename, left, right, step=2.0, z=0.02, uv_tile=4.0, s0=0.0, s1=None):
        """Write a flat strip between lateral offsets `right` (<left) and `left` along [s0, s1]."""
        s1 = self.length if s1 is None else s1
        ss = list(np.arange(s0, s1, step)) + [s1]
        if self.closed and s1 >= self.length - 1e-9:
            ss[-1] = self.length                       # pose() wraps -> seamless loop
        V, T = [], []
        for s in ss:
            x, y, h = self.pose(s)
            nx, ny = -math.sin(h), math.cos(h)
            V.append((x + left * nx, y + left * ny, z))
            V.append((x + right * nx, y + right * ny, z))
            T.append((0.0, s / uv_tile))
            T.append(((left - right) / uv_tile, s / uv_tile))
        F = []
        for i in range(len(ss) - 1):
            a, b, c, d = 2 * i + 1, 2 * i + 2, 2 * i + 3, 2 * i + 4     # OBJ is 1-based
            F.append((a, b, d))
            F.append((a, d, c))
        _write_obj(filename, V, T, F)
        return filename

    def dashed_obj(self, filename, offset, width=0.15, dash=3.0, gap=9.0, z=0.03, solid=False):
        """Lane marking at lateral `offset`: dashed (dash/gap) or solid strips, one OBJ."""
        V, T, F = [], [], []
        period = dash + gap
        s = 0.0
        while s < self.length - 0.5:
            e = self.length if solid else min(s + dash, self.length)
            seg = list(np.arange(s, e, 1.0)) + [e]
            base = len(V)
            for q in seg:
                x, y, h = self.pose(q)
                nx, ny = -math.sin(h), math.cos(h)
                V.append((x + (offset + width / 2) * nx, y + (offset + width / 2) * ny, z))
                V.append((x + (offset - width / 2) * nx, y + (offset - width / 2) * ny, z))
                T.append((0.0, 0.0))
                T.append((1.0, 0.0))
            for i in range(len(seg) - 1):
                a, b, c, d = base + 2 * i + 1, base + 2 * i + 2, base + 2 * i + 3, base + 2 * i + 4
                F.append((a, b, d))
                F.append((a, d, c))
            if solid:
                break
            s += period
        _write_obj(filename, V, T, F)
        return filename


def _write_obj(filename, V, T, F):
    os.makedirs(os.path.dirname(os.path.abspath(filename)), exist_ok=True)
    with open(filename, "w") as f:
        f.write("# PLATOON-X phase-2 road mesh\n")
        for v in V:
            f.write("v %.4f %.4f %.4f\n" % v)
        for t in T:
            f.write("vt %.5f %.5f\n" % t)
        f.write("vn 0 0 1\n")
        for a, b, c in F:
            f.write("f %d/%d/1 %d/%d/1 %d/%d/1\n" % (a, a, b, b, c, c))


# --------------------------------------------------------------------------------- composer

def compose(pieces, ds_int=0.1, x0=0.0, y0=0.0, psi0=0.0):
    """Integrate a curvature program into points. pieces:
         ("line", L) | ("arcL", L, kappa) | ("arc", R, angle_deg)  (+ = left)
         ("clothoid", L, kappa_end)   (curvature changes linearly from the current value)"""
    x, y, psi, k = x0, y0, psi0, 0.0
    out = [(x, y)]
    for p in pieces:
        kind = p[0]
        if kind == "line":
            L, k0, k1 = float(p[1]), 0.0, 0.0
        elif kind == "arcL":
            L, k0, k1 = float(p[1]), float(p[2]), float(p[2])
        elif kind == "arc":
            R, ang = float(p[1]), float(p[2])
            L = R * abs(math.radians(ang))
            k0 = k1 = math.copysign(1.0 / R, ang)
        elif kind == "clothoid":
            L, k0, k1 = float(p[1]), k, float(p[2])
        else:
            raise ValueError(f"unknown piece {kind}")
        if L <= 0:
            k = k1
            continue
        n = max(1, int(math.ceil(L / ds_int)))
        h = L / n
        for j in range(n):
            km = k0 + (k1 - k0) * (j + 0.5) / n
            pm = psi + km * h / 2.0
            x += h * math.cos(pm)
            y += h * math.sin(pm)
            psi += km * h
            out.append((x, y))
        k = k1
    return np.array(out)


def turn(R, ang_deg, Lc):
    """Clothoid-in / arc / clothoid-out turn of total heading change ang_deg (+ left) at radius R."""
    k = math.copysign(1.0 / R, ang_deg)
    A = math.radians(abs(ang_deg))
    Lc = max(0.0, min(Lc, 0.95 * A * R))
    arc_len = max(0.0, (A - Lc / R) * R)
    return [("clothoid", Lc, k), ("arcL", arc_len, k), ("clothoid", Lc, 0.0)]


def _highway():
    return ([("line", 200.0)] + turn(450, 25, 80) + [("line", 150.0)] + turn(400, -30, 80) + [("line", 200.0)]
            + turn(500, 20, 70) + [("line", 300.0)])


def _s_curves():
    p = [("line", 150.0)]
    for i in range(6):
        p += turn(110, 45 if i % 2 == 0 else -45, 35) + [("line", 30.0)]
    return p + [("line", 150.0)]


def _hairpins():
    return ([("line", 100.0)] + turn(28, 150, 22) + [("line", 110.0)] + turn(28, -150, 22) + [("line", 110.0)]
            + turn(28, 150, 22) + [("line", 120.0)])


def _urban():
    return ([("line", 120.0)] + turn(14, 90, 8) + [("line", 110.0)] + turn(14, -90, 8) + [("line", 90.0)]
            + turn(14, -90, 8) + [("line", 110.0)] + turn(14, 90, 8) + [("line", 120.0)])


def _loop():
    half = [("line", 250.0)] + turn(80, 180, 45)
    return half + half


def _full_route():
    return (_highway()[:-1] + [("line", 120.0)] + _s_curves()[1:-1] + [("line", 120.0)]
            + _hairpins()[1:] + _urban()[1:])


BUILTIN = {
    # name: (pieces factory, closed, speed limit m/s, description)
    "straight":    (lambda: [("line", 1500.0)], False, 25.0, "1.5 km straight (Phase-1 reference)"),
    "highway":     (_highway, False, 25.0, "2 km highway: R 400-500 m curves with clothoid transitions"),
    "s_curves":    (_s_curves, False, 20.0, "6 alternating 45 deg bends, R 110 m (country road)"),
    "hairpins":    (_hairpins, False, 15.0, "ghat-style 150 deg hairpins, R 28 m"),
    "urban":       (_urban, False, 12.0, "city block: four 90 deg turns, R 14 m"),
    "loop":        (_loop, True, 22.0, "closed stadium circuit: 2 x 250 m straights, R 80 m ends"),
    "ring":        (lambda: [("arcL", 2 * math.pi * 150.0, 1.0 / 150.0)], True, 18.0, "closed ring, R 150 m"),
    "full_route":  (_full_route, False, 25.0, "highway -> S-curves -> hairpins -> urban, one long route"),
}


def builtin_road(name, ds=0.5, lane_width=3.5, traffic="right"):
    if name not in BUILTIN:
        raise KeyError(f"unknown built-in road '{name}'. Choose: {', '.join(BUILTIN)}")
    fac, closed, vlim, desc = BUILTIN[name]
    pts = compose(fac())
    if closed:
        pts = pts[:-1] if math.hypot(*(pts[-1] - pts[0])) < 0.5 else pts
    return RoadPath(pts, ds=ds, closed=closed, name=name, lane_width=lane_width, traffic=traffic,
                    speed_limit=vlim, source="builtin", meta={"description": desc})
