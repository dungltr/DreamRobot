#!/usr/bin/env python3
"""
A2 Verification Script: Long-stream floating-point stability check (10^5 samples)
for DREAM's sliding-window running-moment accumulators (Section 4.2 & Table S10).
"""

from collections import deque
import math
import numpy as np


class DreamRunningAccumulator:
    """Sliding-window running-sum accumulator matching Algorithm 1 (commit 7bcec6c)."""

    def __init__(self, m_max: int = 500, refresh_interval=None):
        self.m_max = m_max
        self.refresh_interval = refresh_interval
        self.window = deque()
        self.steps_since_refresh = 0

        self.x_anchor = 0.0
        self.y_anchor = 0.0
        self.t_anchor = 0.0

        self.sum_dx = 0.0
        self.sum_dy = 0.0
        self.sum_dx2 = 0.0
        self.sum_dy2 = 0.0
        self.sum_dxdy = 0.0

        self.sum_tl = 0.0
        self.sum_s = 0.0
        self.sum_tl2 = 0.0
        self.sum_s2 = 0.0
        self.sum_tls = 0.0

    def _recompute_from_window(self):
        """Exact two-pass recomputation over current deque to eliminate roundoff drift."""
        self.sum_dx = sum(item[1] for item in self.window)
        self.sum_dy = sum(item[2] for item in self.window)
        self.sum_dx2 = sum(item[1] * item[1] for item in self.window)
        self.sum_dy2 = sum(item[2] * item[2] for item in self.window)
        self.sum_dxdy = sum(item[1] * item[2] for item in self.window)

        self.sum_tl = sum(item[0] for item in self.window)
        self.sum_s = sum(item[3] for item in self.window)
        self.sum_tl2 = sum(item[0] * item[0] for item in self.window)
        self.sum_s2 = sum(item[3] * item[3] for item in self.window)
        self.sum_tls = sum(item[0] * item[3] for item in self.window)

    def update(self, t: float, x: float, y: float, s: float):
        if not self.window:
            self.x_anchor, self.y_anchor, self.t_anchor = x, y, t

        tl = max(0.0, t - self.t_anchor)
        dx = x - self.x_anchor
        dy = y - self.y_anchor

        self.window.append((tl, dx, dy, s))
        self.sum_dx += dx
        self.sum_dy += dy
        self.sum_dx2 += dx * dx
        self.sum_dy2 += dy * dy
        self.sum_dxdy += dx * dy

        self.sum_tl += tl
        self.sum_s += s
        self.sum_tl2 += tl * tl
        self.sum_s2 += s * s
        self.sum_tls += tl * s

        while len(self.window) > self.m_max:
            old_tl, old_dx, old_dy, old_s = self.window.popleft()
            self.sum_dx -= old_dx
            self.sum_dy -= old_dy
            self.sum_dx2 -= old_dx * old_dx
            self.sum_dy2 -= old_dy * old_dy
            self.sum_dxdy -= old_dx * old_dy

            self.sum_tl -= old_tl
            self.sum_s -= old_s
            self.sum_tl2 -= old_tl * old_tl
            self.sum_s2 -= old_s * old_s
            self.sum_tls -= old_tl * old_s

        self.steps_since_refresh += 1
        if self.refresh_interval and self.steps_since_refresh >= self.refresh_interval:
            self._recompute_from_window()
            self.steps_since_refresh = 0

    def scores(self):
        """Returns (L, R2_s, spatial_trace, C_ss) matching Section S5."""
        m = len(self.window)
        if m < 3:
            L = 1.0
            trace = 0.0
        else:
            cxx = self.sum_dx2 - (self.sum_dx * self.sum_dx) / m
            cyy = self.sum_dy2 - (self.sum_dy * self.sum_dy) / m
            cxy = self.sum_dxdy - (self.sum_dx * self.sum_dy) / m
            trace = cxx + cyy
            if trace < 1e-12:
                L = 1.0
            else:
                disc = math.hypot(cxx - cyy, 2.0 * cxy)
                lam1 = 0.5 * (trace + disc)
                L = min(1.0, max(0.5, lam1 / trace))

        if m < 2:
            r2 = 1.0
            css = 0.0
        else:
            css = self.sum_s2 - (self.sum_s * self.sum_s) / m
            dtt = m * self.sum_tl2 - (self.sum_tl * self.sum_tl)
            if css < 1e-12:
                r2 = 1.0
            elif dtt < 1e-12:
                r2 = 0.0
            else:
                num = m * self.sum_tls - self.sum_tl * self.sum_s
                r2 = min(1.0, max(0.0, (num * num) / (dtt * css)))

        return L, r2, trace, css

    def exact_batch_scores(self):
        """Reference two-pass batch computation on the exact same window."""
        arr = np.array(self.window, dtype=np.float64)
        tl, dx, dy, s = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]
        dx_c = dx - np.mean(dx)
        dy_c = dy - np.mean(dy)
        cxx = float(np.sum(dx_c * dx_c))
        cyy = float(np.sum(dy_c * dy_c))
        cxy = float(np.sum(dx_c * dy_c))
        trace = cxx + cyy
        if trace < 1e-12:
            L_ref = 1.0
        else:
            lam1 = 0.5 * (trace + math.hypot(cxx - cyy, 2.0 * cxy))
            L_ref = min(1.0, max(0.5, lam1 / trace))

        tl_c = tl - np.mean(tl)
        s_c = s - np.mean(s)
        css = float(np.sum(s_c * s_c))
        dtt_norm = float(np.sum(tl_c * tl_c))
        if css < 1e-12:
            r2_ref = 1.0
        elif dtt_norm < 1e-12:
            r2_ref = 0.0
        else:
            cts = float(np.sum(tl_c * s_c))
            r2_ref = min(1.0, max(0.0, (cts * cts) / (dtt_norm * css)))
        return L_ref, r2_ref


def run_long_stream_test(n_samples: int = 100_000, coord_offset: float = 1e6, refresh=None):
    acc = DreamRunningAccumulator(m_max=500, refresh_interval=refresh)
    dt = 0.02
    v = 0.2
    heading = math.radians(37.0)
    cos_h, sin_h = math.cos(heading), math.sin(heading)

    max_err_L = 0.0
    max_err_R2 = 0.0
    min_trace = float("inf")
    min_css = float("inf")

    for k in range(n_samples):
        t = k * dt
        s = v * t
        x = coord_offset + s * cos_h
        y = coord_offset + s * sin_h
        acc.update(t, x, y, s)

        if k >= 4 and (k % 100 == 0 or k == n_samples - 1):
            L_inc, R2_inc, trace, css = acc.scores()
            L_ref, R2_ref = acc.exact_batch_scores()
            max_err_L = max(max_err_L, abs(L_inc - L_ref))
            max_err_R2 = max(max_err_R2, abs(R2_inc - R2_ref))
            min_trace = min(min_trace, trace)
            min_css = min(min_css, css)

    print(
        f"Offset={coord_offset:.0e}, refresh={refresh}: "
        f"max|ΔL|={max_err_L:.3e}, max|ΔR2_s|={max_err_R2:.3e}, "
        f"min_trace={min_trace:.3e}, min_Css={min_css:.3e}"
    )
    return max_err_L, max_err_R2


if __name__ == "__main__":
    print("=== A2: 10^5-Sample Sliding-Window Numerical Stability Check ===")
    run_long_stream_test(n_samples=100_000, coord_offset=0.0, refresh=None)
    run_long_stream_test(n_samples=100_000, coord_offset=1e6, refresh=None)
    run_long_stream_test(n_samples=100_000, coord_offset=1e6, refresh=10_000)
