#!/usr/bin/env python3
"""
benchmark_closed_loop_speed.py

Reviewer Phase 2.1 (offline kinematic): demonstrate that the temporal channel
(R_s^2) carries actionable speed information for the return controller.

Scenario (matches the review's corridor description):
  * forward travel is a straight 6 m corridor with two narrow zones;
  * the robot slows to ~0.045 m/s inside each narrow zone and travels at
    ~0.18 m/s in the open segments;
  * after a scheduled vision loss the robot rotates by pi and returns with the
    pure-pursuit controller whose local speed cap is the reconstructed segment
    speed v_ref = |Ds| / T.

We compare DREAM path-only (regress_speed=False) against DREAM path+speed
(regress_speed=True). Both use the same reconstructed-speed controller; the
only difference is whether the stored landmarks retain the speed transitions.

Reported metrics:
  * N stored landmarks,
  * reconstructed v_ref mean inside each narrow zone,
  * return completion time,
  * mean return speed inside each narrow zone,
  * fraction of zone dwell time below the 0.06 m/s safety threshold.

This is an offline kinematic reproduction, not a Gazebo physics run; the
obstacle zones are treated as speed-restricted corridor cells rather than
footprint collisions.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                "src", "vslam_recovery_core", "src"))

import dream_core  # noqa: E402


ZONES = [(2.0, 2.5), (4.0, 4.5)]
V_SLOW = 0.045
V_FAST = 0.18
DT = 0.02
LENGTH = 6.0


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _norm(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _slew(cur, tgt, step):
    d = tgt - cur
    if abs(d) <= step:
        return tgt
    return cur + (step if d > 0.0 else -step)


def _speed_at(x):
    for lo, hi in ZONES:
        if lo <= x <= hi:
            return V_SLOW
    return V_FAST


def make_forward_trace():
    """Return the (t, x, y, psi, s, v) recon layout for the corridor profile."""
    t = 0.0
    x = 0.0
    y = 0.0
    psi = 0.0
    s = 0.0
    recon = []
    while x < LENGTH:
        v = _speed_at(x)
        x += v * DT
        s += v * DT
        t += DT
        recon.append((t, x, y, psi, s, v))
    return recon


def sample_landmarks(recon, regress_speed):
    sm = dream_core.DreamSampler(r2_threshold=0.98, regress_speed=regress_speed)
    idx = []
    for i, (t, x, y, psi, s, v) in enumerate(recon):
        if sm.update(t, x, y, s):
            idx.append(i)
    return idx


def segment_speed_profile(recon, idx):
    """Return (knot_s, knot_v) segment-average speeds between landmarks.

    Each landmark interval defines v_ref = |Ds|/T over that interval; the
    profile is attached to the forward progress s of the interval midpoint so
    the return controller can look it up by current forward position.
    """
    knots_s = []
    knots_v = []
    for k in range(1, len(idx)):
        a, b = idx[k - 1], idx[k]
        ta, xa, ya, pa, sa, va = recon[a]
        tb, xb, yb, pb, sb, vb = recon[b]
        T = tb - ta
        ds = sb - sa
        if T <= 0:
            continue
        knots_s.append(0.5 * (sa + sb))
        knots_v.append(abs(ds) / T)
    return knots_s, knots_v


def lookup_vref(knots_s, knots_v, s_forward):
    """Piecewise-constant lookup of the reconstructed speed at progress s."""
    if not knots_s:
        return V_FAST
    if s_forward <= knots_s[0]:
        return knots_v[0]
    if s_forward >= knots_s[-1]:
        return knots_v[-1]
    for i in range(1, len(knots_s)):
        if s_forward <= knots_s[i]:
            return knots_v[i - 1]
    return knots_v[-1]


def return_replay(recon, idx, knots_s, knots_v):
    """Pure-pursuit return with the reconstructed speed as the local cap.

    Returns (completion_time, zone_speed_sum, zone_time, zone_slow_time,
             finished).
    """
    if len(idx) < 1:
        return float("inf"), 0.0, 0.0, 0.0, False

    forward = [(recon[i][1], recon[i][2]) for i in idx]
    x = recon[-1][1]
    y = recon[-1][2]
    yaw = recon[-1][3]
    s_forward = recon[-1][4]

    # pi-turn (closed-loop on heading)
    target = _norm(yaw + math.pi)
    rt = 0.0
    while rt < 12.0:
        err = _norm(target - yaw)
        if abs(err) < 0.03:
            break
        w = _clamp(2.0 * err, -0.8, 0.8)
        yaw = _norm(yaw + w * DT)
        rt += DT

    path = [(x, y)] + list(reversed(forward))
    if math.hypot(path[-1][0], path[-1][1]) > 1e-3:
        path.append((0.0, 0.0))

    # dense resample of the return polyline
    samples = []
    for i in range(len(path) - 1):
        x0, y0 = path[i]
        x1, y1 = path[i + 1]
        seg = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(seg / 0.05)))
        for j in range(n):
            f = j / n
            samples.append((x0 + (x1 - x0) * f, y0 + (y1 - y0) * f))
    samples.append(path[-1])

    def lookahead_goal():
        best = 0
        best_d = float("inf")
        for i, (px, py) in enumerate(samples):
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best_d:
                best_d = d
                best = i
        acc = 0.0
        for i in range(best, len(samples) - 1):
            acc += math.hypot(samples[i + 1][0] - samples[i][0],
                              samples[i + 1][1] - samples[i][1])
            if acc >= 0.45:
                return samples[i + 1]
        return samples[-1]

    last_v = 0.0
    last_w = 0.0
    t = 0.0
    finished = False

    zone_speed_sum = 0.0
    zone_time = 0.0
    zone_slow_time = 0.0

    while t < 180.0:
        dstart = math.hypot(x, y)
        if dstart < 0.03:
            finished = True
            break
        gx, gy = lookahead_goal()
        alpha = _norm(math.atan2(gy - y, gx - x) - yaw)

        v_ref = lookup_vref(knots_s, knots_v, s_forward)
        v_base = v_ref * max(0.0, math.cos(alpha))
        approach = _clamp(dstart / 0.4, 0.0, 1.0)
        v_des = min(v_base, max(0.02, v_ref * approach))

        w_des = 2.0 * v_des * math.sin(alpha) / max(0.45, 1e-3)
        w_des = _clamp(w_des, -0.25, 0.25)

        v = _slew(last_v, v_des, 0.20 * DT)
        w = _slew(last_w, w_des, 0.50 * DT)
        last_v = v
        last_w = w
        v = max(0.0, v)
        w = _clamp(w, -0.25, 0.25)

        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = _norm(yaw + w * DT)
        s_forward -= v * DT
        t += DT

        in_zone = any(lo <= x <= hi for lo, hi in ZONES)
        if in_zone:
            zone_speed_sum += v * DT
            zone_time += DT
            if v <= 0.06:
                zone_slow_time += DT

    return t, zone_speed_sum, zone_time, zone_slow_time, finished


def main():
    recon = make_forward_trace()
    results = {}
    for name, regress in (("path-only", False), ("path+speed", True)):
        idx = sample_landmarks(recon, regress)
        knots_s, knots_v = segment_speed_profile(recon, idx)
        t_end, zsum, ztime, zslow, finished = return_replay(
            recon, idx, knots_s, knots_v)

        # reconstructed v_ref inside each narrow zone
        zone_vrefs = []
        for lo, hi in ZONES:
            smid = (lo + hi) / 2.0
            zone_vrefs.append(lookup_vref(knots_s, knots_v, smid))

        results[name] = {
            "N": len(idx),
            "zone_vref": zone_vrefs,
            "return_time_s": round(t_end, 2) if finished else None,
            "zone_mean_speed": (round(zsum / ztime, 3) if ztime > 0 else None),
            "zone_slow_frac": (round(zslow / ztime, 3) if ztime > 0 else None),
            "finished": finished,
        }

    print("=" * 76)
    print("Offline kinematic speed-replay comparison (two narrow zones)")
    print("=" * 76)
    print(f"{'config':<12} | {'N':>3} | {'v_ref zone1':>11} | "
          f"{'v_ref zone2':>11} | {'return t (s)':>12} | "
          f"{'zone mean v':>12} | {'zone slow frac':>15}")
    print("-" * 76)
    for name, r in results.items():
        v1, v2 = r["zone_vref"]
        rt = r["return_time_s"] if r["finished"] else "timeout"
        zmv = r["zone_mean_speed"] if r["zone_mean_speed"] is not None else "-"
        zsf = r["zone_slow_frac"] if r["zone_slow_frac"] is not None else "-"
        print(f"{name:<12} | {r['N']:>3} | {v1:>11.3f} | {v2:>11.3f} | "
              f"{rt:>12} | {zmv:>12} | {zsf:>15}")

    out = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                       "bench_data", "closed_loop_speed.csv")
    with open(out, "w") as fh:
        fh.write("config,N,zone1_vref,zone2_vref,return_time_s,"
                 "zone_mean_speed,zone_slow_frac,finished\n")
        for name, r in results.items():
            v1, v2 = r["zone_vref"]
            fh.write(f"{name},{r['N']},{v1:.6f},{v2:.6f},"
                     f"{r['return_time_s']},{r['zone_mean_speed']},"
                     f"{r['zone_slow_frac']},{int(r['finished'])}\n")
    print(f"\n[OK] wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
