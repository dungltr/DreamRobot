#!/usr/bin/env python3
"""Read-only descriptive audit of the exact Intel CLF used for Table 10.
No DREAM sampler, controller, benchmark, timing, or simulation is executed.
Input must match the author's recorded byte size and SHA-256.
Parser: benchmark_real_intel_comparison.py at 063810c (ODOM records, t=parts[7],
strictly increasing timestamp filter in input order).
Usage: python3 DREAM-Intel-window-descriptive-audit.py bench_data/real_intel/intel.clf
"""
import argparse
import hashlib
import json
import math
import statistics
from pathlib import Path

EXPECTED_SHA256 = '8db0ad6231b48bad4118e6a2dc78e83213b2c306be3b4ed80a90969891abfe7b'
EXPECTED_BYTES = 16433447
EXPECTED_N = 23908
M = 500


def quantile_linear(sorted_values, p):
    if not sorted_values:
        raise ValueError('empty array')
    h = (len(sorted_values) - 1) * p
    i = int(math.floor(h))
    j = min(i + 1, len(sorted_values) - 1)
    return sorted_values[i] + (h-i) * (sorted_values[j]-sorted_values[i])


def audit(path):
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if len(raw) != EXPECTED_BYTES or digest != EXPECTED_SHA256:
        raise SystemExit(f'Input differs from recorded Table 10 artifact: bytes={len(raw)}, SHA256={digest}; stop.')
    rows = []
    last_t = -math.inf
    n_raw = 0
    for line in raw.decode('utf-8', errors='ignore').splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split()
        if parts[0] != 'ODOM' or len(parts) < 8:
            continue
        # Same positional and timestamp columns as the manuscript parser.
        x, y, theta, v, w, t = map(float, [parts[1],parts[2],parts[3],parts[4],parts[5],parts[7]])
        n_raw += 1
        if t > last_t:
            if not all(math.isfinite(z) for z in (t,x,y,theta,v,w)):
                raise SystemExit('Non-finite filtered ODOM record; inspect parser equivalence.')
            rows.append((t,x,y)); last_t=t
    if len(rows) != EXPECTED_N:
        raise SystemExit(f'Unexpected filtered count: {len(rows)}; stop.')
    times = [r[0] for r in rows]
    intervals = [t1-t0 for t0,t1 in zip(times,times[1:])]
    increments = [math.hypot(b[1]-a[1], b[2]-a[2]) for a,b in zip(rows,rows[1:])]
    duration = times[-1]-times[0]
    length = math.fsum(increments)
    # Reported 2691.3 s and 508.7 m are rounded to one decimal.
    if not (abs(duration-2691.3) < 0.050001 and abs(length-508.7) < 0.050001):
        raise SystemExit(f'Unexpected duration or path length: {duration}, {length}; inspect input/parser.')
    spans = sorted(times[i+M-1]-times[i] for i in range(len(times)-M+1))
    zeros = sum(d == 0.0 for d in increments)
    return {
        'input_sha256': digest, 'input_bytes': len(raw),
        'parser_ref': '063810c1e4e81cede208cd8bba29175507ca701f',
        'raw_odom_records': n_raw, 'filtered_samples': len(rows),
        'duration_s': duration, 'path_length_m': length,
        'interval_count': len(intervals), 'median_interval_s': statistics.median(intervals),
        'mean_interval_s': statistics.fmean(intervals), 'max_interval_s': max(intervals),
        'full_cap_sample_count': M, 'contiguous_full_cap_blocks': len(spans),
        'full_cap_span_s_quantiles_linear': {f'p{p}': quantile_linear(spans,p/100) for p in (0,5,25,50,75,95,100)},
        'exact_zero_displacement_pairs': zeros,
        'exact_zero_displacement_fraction': zeros/len(increments),
        'scope': 'Contiguous full-cap input blocks, not active DREAM windows conditioned on resets; no event attribution or benchmark re-execution.'
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clf', type=Path)
    print(json.dumps(audit(parser.parse_args().clf), indent=2, allow_nan=False))
