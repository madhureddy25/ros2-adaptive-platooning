# -*- coding: utf-8 -*-
"""
mc_utils.py  --  small shared helpers for the Monte-Carlo scripts (ADDITIVE).

  t95(n)             two-sided 95 % Student-t critical value for n samples (df = n - 1). With 8-25 seeds
                     the normal value 1.96 makes confidence intervals 5-17 % too narrow.
  ci95(xs)           mean +- t95(n) * s / sqrt(n)   (NaN/None ignored)
  safe_output(path)  if `path` already exists, MOVE it to <name>_prev_<timestamp><ext> (nothing is deleted)
                     and return `path`, so a new run can never silently overwrite an earlier campaign.
  tagged(path, tag)  <name>_<tag><ext> (tag sanitised), or `path` when tag is empty.
"""
from __future__ import annotations

import math
import os
import re
import time

_T975 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262,
         10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101,
         19: 2.093, 20: 2.086, 21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060, 26: 2.056, 27: 2.052,
         28: 2.048, 29: 2.045, 30: 2.042, 40: 2.021, 50: 2.009, 60: 2.000, 80: 1.990, 100: 1.984, 120: 1.980}


def t95(n):
    """Two-sided 95 % t critical value for a sample of size n (df = n - 1)."""
    df = int(n) - 1
    if df < 1:
        return float("nan")
    try:                                              # exact when SciPy is installed
        from scipy.stats import t as _t
        return float(_t.ppf(0.975, df))
    except Exception:
        pass
    if df in _T975:
        return _T975[df]
    keys = sorted(_T975)
    if df > keys[-1]:                                 # interpolate in 1/df towards 1.96
        a, b = keys[-1], float("inf")
        fa, fb = _T975[a], 1.959964
    else:
        a = max(k for k in keys if k < df)
        b = min(k for k in keys if k > df)
        fa, fb = _T975[a], _T975[b]
    ia, ib = 1.0 / a, (0.0 if b == float("inf") else 1.0 / b)
    w = (1.0 / df - ib) / (ia - ib)
    return fb + w * (fa - fb)


def clean(xs):
    return [x for x in xs if x is not None and not (isinstance(x, float) and math.isnan(x))]


def mean(xs):
    xs = clean(xs)
    return sum(xs) / len(xs) if xs else float("nan")


def std(xs):
    xs = clean(xs)
    if len(xs) < 2:
        return 0.0
    m = mean(xs)
    return math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1))


def ci95(xs):
    xs = clean(xs)
    if len(xs) < 2:
        m = mean(xs)
        return (m, m)
    m, h = mean(xs), t95(len(xs)) * std(xs) / math.sqrt(len(xs))
    return (m - h, m + h)


def pct(xs, p):
    xs = sorted(clean(xs))
    if not xs:
        return float("nan")
    k = (len(xs) - 1) * p / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return xs[lo] if lo == hi else xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def tagged(path, tag):
    tag = re.sub(r"[^A-Za-z0-9_.+-]+", "-", (tag or "").strip()).strip("-")
    if not tag:
        return path
    base, ext = os.path.splitext(path)
    return f"{base}_{tag}{ext}"


def safe_output(path):
    """Keep an existing result file: move it aside (never delete), then the caller writes `path`."""
    if os.path.exists(path):
        base, ext = os.path.splitext(path)
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(os.path.getmtime(path)))
        dst = f"{base}_prev_{stamp}{ext}"
        k = 1
        while os.path.exists(dst):
            dst = f"{base}_prev_{stamp}_{k}{ext}"
            k += 1
        try:
            os.replace(path, dst)
            print(f"  [kept] previous {os.path.basename(path)} -> {os.path.basename(dst)}")
        except OSError as e:
            print(f"  [WARN] could not move the previous {os.path.basename(path)} aside ({e}); it will be overwritten")
    return path
