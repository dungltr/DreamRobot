#!/usr/bin/env python3
"""
A4 Benchmark Script: Common-domain, payload-only evaluation on Intel Research Lab
laser-odometry log (intel.clf), comparing DREAM against Segment-error and OPW-TR.
"""

from collections import deque
import math
from pathlib import Path
import sys
import time
import tracemalloc
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent / "src" / "vslam_recovery_core" / "src"))

import dream_core  # noqa: E402


def load_carmen_odom(clf_path):
    """Parse ODOM records from CARMEN .clf log and filter duplicate/out-of-order timestamps."""
    raw_rows = []
    with open(clf_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if parts[0] == "ODOM" and len(parts) >= 8:
                x, y, theta = float(parts[1]), float(parts[2]), float(parts[3])
                v, w = float(parts[4]), float(parts[5])
                t = float(parts[7])
                raw_rows.append((t, x, y, theta, v, w))

    filtered = []
    last_t = -float("inf")
    for row in raw_rows:
        if row[0] > last_t:
            filtered.append(row)
            last_t = row[0]

    t = np.array([r[0] for r in filtered], dtype=np.float64)
    x = np.array([r[1] for r in filtered], dtype=np.float64)
    y = np.array([r[2] for r in filtered], dtype=np.float64)
    theta = np.array([r[3] for r in filtered], dtype=np.float64)
    v = np.array([r[4] for r in filtered], dtype=np.float64)
    w = np.array([r[5] for r in filtered], dtype=np.float64)

    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(ds)])
    return t, x, y, theta, v, w, s


def run_dream(t, x, y, s, tau=0.98, m_min=5, m_max=500, spacing=0.2, regress_speed=True):
    """Causal DREAM sampler using the canonical dream_core.DreamSampler (commit 7bcec6c).

    Returns the raw emitted indices (start landmark plus regression events), without
    wrapper-added endpoints.
    """
    sm = dream_core.DreamSampler(
        r2_threshold=tau, min_window_size=m_min, max_window_size=m_max,
        regress_speed=regress_speed, min_event_spacing=spacing,
        max_window_arc=None, max_segment_length=None)
    emitted = []
    for i in range(len(t)):
        if sm.update(t[i], x[i], y[i], s[i]):
            emitted.append(i)
    return emitted


def run_segment_error(x, y, eps=0.05):
    """Causal online-PLA trigger using clamped point-to-segment distance."""
    n = len(x)
    emitted = [0]
    anchor = 0
    for i in range(2, n):
        ax, ay = x[anchor], y[anchor]
        bx, by = x[i], y[i]
        vx, vy = bx - ax, by - ay
        v2 = vx * vx + vy * vy

        px = x[anchor + 1 : i] - ax
        py = y[anchor + 1 : i] - ay

        if v2 < 1e-18:
            max_d = float(np.max(np.hypot(px, py)))
        else:
            # Project onto segment [A, B] and clamp u to [0, 1]
            u = np.clip((px * vx + py * vy) / v2, 0.0, 1.0)
            dx = px - u * vx
            dy = py - u * vy
            max_d = float(np.max(np.hypot(dx, dy)))

        if max_d > eps:
            emitted.append(i - 1)
            anchor = i - 1
    return emitted


def run_opw_tr(t, x, y, eps=0.05):
    """Opening-Window Time-Ratio (OPW-TR, Meratnia & de By 2004)."""
    n = len(t)
    emitted = [0]
    anchor = 0
    for i in range(2, n):
        dt_span = t[i] - t[anchor]
        if dt_span <= 0.0:
            continue
        ratios = (t[anchor + 1 : i] - t[anchor]) / dt_span
        x_hat = x[anchor] + ratios * (x[i] - x[anchor])
        y_hat = y[anchor] + ratios * (y[i] - y[anchor])
        max_sed = float(np.max(np.hypot(x[anchor + 1 : i] - x_hat, y[anchor + 1 : i] - y_hat)))
        if max_sed > eps:
            emitted.append(i - 1)
            anchor = i - 1
    return emitted


def evaluate_common_domain_payload(indices, t, x, y, s):
    """Common-domain evaluation ({0} U indices U {n-1}) using ONLY the seven-field payload."""
    n = len(t)
    full_idx = sorted(set([0] + list(indices) + [n - 1]))
    N_stored = len(full_idx)

    T_k = np.diff(t[full_idx])
    ds_k = np.diff(s[full_idx])
    xk = x[full_idx]
    yk = y[full_idx]

    t_knots = np.concatenate([[0.0], np.cumsum(T_k)])
    s_knots = np.concatenate([[0.0], np.cumsum(ds_k)])
    t_rel = t - t[0]

    seg = np.searchsorted(t_knots, t_rel, side="right") - 1
    seg = np.clip(seg, 0, len(T_k) - 1)
    alpha = np.where(T_k[seg] > 0, (t_rel - t_knots[seg]) / T_k[seg], 0.0)
    alpha = np.clip(alpha, 0.0, 1.0)

    s_hat = s_knots[seg] + alpha * ds_k[seg]
    e_s_payload = float(np.max(np.abs(s[:-1] - s_hat[:-1])))

    pts = np.column_stack([x, y])
    max_path_err = 0.0
    for k in range(len(full_idx) - 1):
        i0, i1 = full_idx[k], full_idx[k + 1]
        if i1 <= i0 + 1:
            continue
        p0 = np.array([xk[k], yk[k]])
        p1 = np.array([xk[k + 1], yk[k + 1]])
        v = p1 - p0
        v2 = float(np.dot(v, v))
        sub = pts[i0 + 1 : i1] - p0
        if v2 < 1e-18:
            d = np.hypot(sub[:, 0], sub[:, 1])
        else:
            u = np.clip((sub @ v) / v2, 0.0, 1.0)
            proj = np.outer(u, v)
            diff = sub - proj
            d = np.hypot(diff[:, 0], diff[:, 1])
        max_path_err = max(max_path_err, float(np.max(d)))

    return N_stored, max_path_err, e_s_payload


def profile_method(fn, n_samples: int, repeats: int = 7):
    tracemalloc.start()
    out = fn()
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()

    best_dt = float("inf")
    for _ in range(repeats):
        t0 = time.perf_counter()
        out = fn()
        best_dt = min(best_dt, time.perf_counter() - t0)
    us_per_sample = (best_dt * 1e6) / n_samples
    return out, us_per_sample, peak / 1024.0


if __name__ == "__main__":
    clf_file = Path("bench_data/real_intel/intel.clf")
    t, x, y, theta, v, w, s = load_carmen_odom(clf_file)
    n_samples = len(t)
    print(f"Loaded {n_samples} filtered samples, duration={t[-1]-t[0]:.1f}s, length={s[-1]:.1f}m\n")

    configs = [
        ("DREAM path-only (tau=0.98)", lambda: run_dream(t, x, y, s, tau=0.98, regress_speed=False)),
        ("DREAM path+speed (tau=0.98)", lambda: run_dream(t, x, y, s, tau=0.98, regress_speed=True)),
        ("Segment-error (eps=0.05 m)", lambda: run_segment_error(x, y, eps=0.05)),
        ("Segment-error (eps=0.10 m)", lambda: run_segment_error(x, y, eps=0.10)),
        ("OPW-TR (eps=0.05 m)", lambda: run_opw_tr(t, x, y, eps=0.05)),
        ("OPW-TR (eps=0.10 m)", lambda: run_opw_tr(t, x, y, eps=0.10)),
    ]

    print(f"{'Method':<28} | {'N_raw':>6} | {'N_stored':>8} | {'Path err (m)':>12} | {'e_s payload (m)':>15} | {'us/sample':>10} | {'Peak (KiB)':>10}")
    print("-" * 105)
    for name, fn in configs:
        raw_idx, us_samp, peak_kib = profile_method(fn, n_samples)
        n_stored, path_err, es_pay = evaluate_common_domain_payload(raw_idx, t, x, y, s)
        print(f"{name:<28} | {len(raw_idx):>6} | {n_stored:>8} | {path_err:>12.3f} | {es_pay:>15.3f} | {us_samp:>10.2f} | {peak_kib:>10.1f}")
