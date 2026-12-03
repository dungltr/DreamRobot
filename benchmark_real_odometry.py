#!/usr/bin/env python3
"""
benchmark_real_odometry.py

Reviewer Phase 2.2: run the DREAM compressor on a real, irregularly-sampled
robot odometry trace and check the payload-only elapsed-time decoder.

Input: `bench_data/real_intel/intel.clf` (Intel Research Lab laser-odometry
log, 26915 ODOM messages over ~45 min; the CarMen `ODOM` line carries
(x, y, theta, vx, vy, omega, ipc_timestamp, hostname, logger_timestamp)).

The reconstructed (t, x, y, psi, s, v) layout matches the manuscript:
s is cumulative travelled distance and v = |Ds| / Dt for the reconstruction.

Two decoders are compared:
  * index-based interpolation (the archived decoder): interpolates retained
    progress linearly in *sample index*, which is exact only when timestamps
    are affine within each interval;
  * payload-only elapsed-time decoder: reconstructs relative knot times
    tau_k = sum_{j=2..k} T_j and progress sigma_k = sum_{j=2..k} Ds_j, then
    interpolates in elapsed time. This is the decoder a deployed robot can
    run from the stored (T_k, Ds_k) payload only.

Reported per configuration: N_stored, and the maximum progress error e_s for
both decoders.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                "src", "vslam_recovery_core", "src"))

import dream_core  # noqa: E402


def load_intel_odom(path):
    """Parse the Intel ODOM messages into (t, x, y, psi, s, v) records.

    The IPC timestamps are jittered (a small number of duplicate or slightly
    out-of-order stamps); these samples are skipped so the reconstructed trace
    has strictly increasing time, as required by the manuscript decoders.
    """
    recon = []
    prev_t = None
    prev_x = prev_y = 0.0
    s = 0.0
    with open(path) as fh:
        for line in fh:
            if not line.startswith("ODOM"):
                continue
            p = line.split()
            if len(p) < 8:
                continue
            t = float(p[7])
            if prev_t is not None and t <= prev_t:
                continue
            x = float(p[1])
            y = float(p[2])
            psi = float(p[3])
            if prev_t is not None:
                dt = t - prev_t
                if dt > 0:
                    ds = math.hypot(x - prev_x, y - prev_y)
                    s += ds
                    v = ds / dt
                else:
                    v = 0.0
            else:
                v = 0.0
            recon.append((t, x, y, psi, s, v))
            prev_t = t
            prev_x = x
            prev_y = y
    return recon


def dream_indices(recon, regress_speed):
    sm = dream_core.DreamSampler(r2_threshold=0.98, regress_speed=regress_speed)
    idx = []
    for i, (t, x, y, psi, s, v) in enumerate(recon):
        if sm.update(t, x, y, s):
            idx.append(i)
    return idx


def es_index_decoder(recon, idx):
    """Archived index-based linear interpolation of retained progress."""
    if len(idx) < 2:
        return float("nan")
    j = 0
    worst = 0.0
    i0 = idx[0]
    for i in range(i0, idx[-1] + 1):
        while j + 1 < len(idx) and idx[j + 1] <= i:
            j += 1
        if j + 1 >= len(idx):
            break
        a, b = idx[j], idx[j + 1]
        sa = recon[a][4]
        sb = recon[b][4]
        frac = (i - a) / (b - a) if b > a else 0.0
        shat = sa + frac * (sb - sa)
        worst = max(worst, abs(recon[i][4] - shat))
    return worst


def es_payload_decoder(recon, idx):
    """Payload-only elapsed-time decoder: knots from sum(T_j), sum(Ds_j)."""
    if len(idx) < 2:
        return float("nan")
    # Knots in elapsed time relative to the first landmark.
    tau = [0.0]
    sigma = [recon[idx[0]][4]]
    for k in range(1, len(idx)):
        a, b = idx[k - 1], idx[k]
        T = recon[b][0] - recon[a][0]
        Ds = recon[b][4] - recon[a][4]
        tau.append(tau[-1] + T)
        sigma.append(sigma[-1] + Ds)

    worst = 0.0
    t0 = recon[idx[0]][0]
    j = 0
    for i in range(idx[0], idx[-1] + 1):
        t = recon[i][0] - t0
        while j + 1 < len(tau) and tau[j + 1] <= t:
            j += 1
        if j + 1 >= len(tau):
            break
        span = tau[j + 1] - tau[j]
        frac = (t - tau[j]) / span if span > 0 else 0.0
        shat = sigma[j] + frac * (sigma[j + 1] - sigma[j])
        worst = max(worst, abs(recon[i][4] - shat))
    return worst


def main():
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                        "bench_data", "real_intel", "intel.clf")
    recon = load_intel_odom(path)
    if not recon:
        print("no ODOM records parsed")
        return 1

    ts = [r[0] for r in recon]
    dts = sorted(b - a for a, b in zip(ts, ts[1:]) if b > a)
    print("=" * 76)
    print("Real odometry trace: Intel Research Lab (intel.clf)")
    print("=" * 76)
    print(f"samples: {len(recon)}")
    print(f"span: {ts[-1]-ts[0]:.1f} s")
    print(f"dt min/median/max: {dts[0]:.5f} / {dts[len(dts)//2]:.5f} / "
          f"{dts[-1]:.5f} s")
    print(f"path length (cumulative): {recon[-1][4]:.2f} m")

    rows = []
    print("-" * 76)
    print(f"{'config':<12} | {'N_stored':>8} | {'e_s index (m)':>13} | "
          f"{'e_s payload (m)':>15}")
    print("-" * 76)
    for name, regress in (("path-only", False), ("path+speed", True)):
        idx = dream_indices(recon, regress)
        ei = es_index_decoder(recon, idx)
        ep = es_payload_decoder(recon, idx)
        rows.append((name, len(idx), ei, ep))
        print(f"{name:<12} | {len(idx):>8} | {ei:>13.3f} | {ep:>15.3f}")

    out = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                       "bench_data", "real_odometry_results.csv")
    with open(out, "w") as fh:
        fh.write("config,N_stored,e_s_index_m,e_s_payload_m\n")
        for name, n, ei, ep in rows:
            fh.write(f"{name},{n},{ei:.6f},{ep:.6f}\n")
    print(f"\n[OK] wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
