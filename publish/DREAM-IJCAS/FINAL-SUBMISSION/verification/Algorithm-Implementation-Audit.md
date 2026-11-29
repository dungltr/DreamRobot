# Algorithm-Implementation-Audit.md — WP2

**Scope:** DREAM core sampler (`src/vslam_recovery_core/src/dream_core.py`), benchmark integration/decoder (`run_gazebo_benchmark.py`), and the return controller (`src/vslam_recovery_core/src/recovery_controller.cpp` + offline replay in the benchmark scripts).

**Snapshot:** `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e` (checked locally; the sampled/decoder functions below are byte-identical to the snapshot — see `SHA256-Verification.txt`).

**Convention for statuses:** PASS (verified against code), FAIL (verified mismatch), BLOCKED (insufficient source/data), NOT APPLICABLE.

---

### ID: WP2-001 — Motion integration (Euler vs exact unicycle)

- Priority: P1
- Manuscript location: System Model, Eq. (1); ESM S4.1/S23
- Expected behavior / claim: odometry is integrated from supplied velocity; progress increment obtained by integrating longitudinal velocity.
- Actual behavior / evidence:
  - Clean traces — `run_gazebo_benchmark.py::reconstruct` (lines 246–260): heading is integrated as `psi += w*dt` (first-order Euler) only when `0 < dt < 0.5`; progress is accumulated as `s += hypot(x - prev_x, y - prev_y)` (cumulative Euclidean polyline length between consecutive recorded positions), **not** `∫v dt`.
  - Noisy traces — `reconstruct_noisy` (lines 666–688): Euler integration `psi += wn*dt; x += vn*cos(psi)*dt; y += vn*sin(psi)*dt; s += vn*dt`, with `vn = max(0, v + sigma_v*noise)`.
- Source: `run_gazebo_benchmark.py`, `reconstruct` / `reconstruct_noisy`.
- Reproduction: `python3 -c "import run_gazebo_benchmark as rb; ..."` (or read the functions above).
- Status: **RESOLVED (2026-11-28)** — manuscript reworded to state that clean progress is accumulated as position-increment polyline length and the noisy protocol integrates clipped velocity.
- Proposed correction (English, ready for LaTeX): "On clean recorded traces, $s$ is the cumulative Euclidean polyline length between consecutive recorded positions (equal to arc length in the limit of fine sampling); the noisy two-state protocol instead integrates the (clipped) noisy longitudinal velocity."
- Impact on existing results: none expected (clean numbers unchanged).
- Supervisor decision required: Yes (wording only).

---

### ID: WP2-002 — Timestamp handling

- Priority: P1
- Manuscript location: System Model; ESM S9/S10 (guards)
- Expected behavior / claim: duplicate/out-of-order/zero-dt handling specified.
- Actual behavior / evidence:
  - `DreamSampler.update` uses `t_local = max(0.0, t - self._anchor)`; it does **not** itself reject duplicate/out-of-order timestamps — it appends and scores whatever arrives.
  - The clean integrator `reconstruct` skips samples where `not (0 < dt < 0.5)` (drops `dt<=0` and `dt>=0.5`).
  - Guard tests (`test_dream_guards.py`) record "no crash" for duplicate/out-of-order/zero-variance inputs; the manuscript correctly reports these as completion/observed counts, not accuracy guarantees.
- Source: `dream_core.py::DreamSampler.update`; `run_gazebo_benchmark.py::reconstruct`; `test_dream_guards.py`.
- Status: PASS (with documented limitation; no numerical-stability or accuracy claim is made by the manuscript for degenerate timestamps).
- Proposed correction: none required.
- Impact: none.
- Supervisor decision required: No.

---

### ID: WP2-003 — First record / sentinel serialization

- Priority: P1
- Manuscript location: Eq. (1); Algorithm 2; ESM S9
- Expected behavior / claim: first retained sample establishes origin and defines no interval.
- Actual behavior / evidence: `DreamSampler.update` seeds the window on the first sample, increments `n_events`, and returns True (start landmark). No interval is emitted for it; the decoder only iterates intervals `[idx[j], idx[j+1])`.
- Source: `dream_core.py::DreamSampler.update` (lines 247–253).
- Status: PASS.
- Proposed correction: none.
- Impact: none.
- Supervisor decision required: No.

---

### ID: WP2-004 — Decoder boundary convention

- Priority: P1
- Manuscript location: Eq. (4); ESM S23; Table 9/S20 metrics
- Expected behavior / claim: `e_s`, `e_v` use linear interpolation / segment-average speed.
- Actual behavior / evidence:
  - `benchmark_speed_channel.arc_s_error` / `arc_v_error` advance the interval index with `while idx[j+1] <= i: j += 1`, so a sample exactly at a right knot `i == idx[j+1]` is attributed to the **next** interval (right-open `[left, right)` convention).
  - `e_v` at a knot uses the following interval's `Δs/ΔT`; `e_s` linearly interpolates accumulated `s` between the enclosing landmarks.
- Source: `benchmark_speed_channel.py` (lines 45–83).
- Status: PASS; convention now recorded in `Temporal-Maxima-Verification.md`.
- Proposed correction: none.
- Impact: none.
- Supervisor decision required: No.

---

### ID: WP2-005 — Score degeneracy and clipping

- Priority: P1
- Manuscript location: Eq. (2)/(3); ESM S10
- Expected behavior / claim: zero spatial variance -> L=1; constant progress / degenerate time variance -> R^2 handled.
- Actual behavior / evidence:
  - `PathLinearityAccumulator.linearity`: `n<3 -> 1.0`; `trace < 1e-12 -> 1.0`; result clamped to `[0.5, 1.0]`.
  - `LinFitAccumulator.r2`: `n<2 -> 1.0`; `sst < 1e-12 -> 1.0`; `denom < 1e-12 -> 0.0`; result clamped to `[0.0, 1.0]`.
- Source: `dream_core.py` (lines 70–90, 129–146).
- Status: PASS (matches the manuscript's stated conventions).
- Proposed correction: none.
- Impact: none.
- Supervisor decision required: No.

---

### ID: WP2-006 — Algorithm 2 (sampler) vs code

- Priority: P0
- Manuscript location: Algorithm 2; Section "Decision rule"
- Expected behavior / claim: eligible regression event takes priority; otherwise eligible length flush may emit.
- Actual behavior / evidence:
  - `DreamSampler.update` checks the flush (`max_segment_length`) **only inside the `goodness >= threshold` branch** (i.e., only while the window looks linear). If `goodness < threshold` but the spacing guard suppresses the regression event, the function returns `False` and does **not** evaluate the flush.
  - The manuscript's `\ElsIf` structure (Algorithm 2) would reach the flush check whenever the regression event did not fire, including `goodness < threshold AND spacing not met`.
- Source: `dream_core.py::DreamSampler.update` (lines 263–279) vs `DREAM-IJCAS.tex` Algorithm 2.
- Status: **RESOLVED (2026-11-28)** — Algorithm 2 restructured so the segment-length flush is evaluated only in the linear regime ($G\ge\tau$), matching `DreamSampler.update`.
- Proposed correction: align Algorithm 2 with the code (flush is evaluated only in the linear regime), or change the code to match the prose "flush is independent of spacing". Dmax is off in the benchmark and 1.0 m in the corridor demo, so reported results are unaffected.
- Impact on existing results: none (benchmark uses Dmax off).
- Supervisor decision required: Yes.

---

### ID: WP2-007 — Algorithm 1 (return controller) vs code

- Priority: P0
- Manuscript location: Algorithm 1; ESM S4.1/S23
- Expected behavior / claim: π-turn, timeout, slew, lookahead, nearest-point, corridor/synthetic variants.
- Actual behavior / evidence:
  - `recovery_controller.cpp` and the offline `benchmark_*` replay implement: closed-loop π-turn (`|ω|≤0.8`), 180 s timeout (rotation phase has a separate 12 s deadline), slew `0.20 m/s²` / `0.50 rad/s²`, lookahead `0.45 m`, base speed `0.12 m/s`, near-origin slowdown `min(v, max(0.02, v_max·min(d/0.4,1)))`, nearest sample via first-min scan (ties to the lowest index), corridor driver supervisory stop `<0.06 m` (separate from controller `0.03 m`).
- Source: `recovery_controller.cpp` (lines 315–404); `benchmark_m9_corner_sweep.py` replay; `run_headless_auto_test.py` (0.06 m supervisory stop).
- Status: PASS.
- Proposed correction: none.
- Impact: none.
- Supervisor decision required: No.

---

### ID: WP2-008 — Numerical conditioning

- Priority: P1
- Manuscript location: Limitations (raw-moment cancellation)
- Expected behavior / claim: running sums, no online centering; cancellation documented, not certified.
- Actual behavior / evidence: `LinFitAccumulator` uses window-local time; `PathLinearityAccumulator` uses absolute (x, y) raw moments. The manuscript already documents the cancellation scale and states the large-coordinate guard checks completion/count, not eigenvalue accuracy.
- Source: `dream_core.py` accumulators; `DREAM-IJCAS.tex` Limitations.
- Status: PASS (limitation is stated, not overclaimed).
- Proposed correction: none.
- Impact: none.
- Supervisor decision required: No.

---

### ID: WP2-009 — Complexity

- Priority: P1
- Manuscript location: Section "Decision rule"; Algorithm 2
- Expected behavior / claim: amortized O(1) per sample; O(mmax) working storage; O(N) output.
- Actual behavior / evidence: add/remove update fixed accumulators; each dropped sample is removed once (size cap or arc cap); output is the emitted list.
- Source: `dream_core.py::DreamSampler`.
- Status: PASS.
- Proposed correction: none.
- Impact: none.
- Supervisor decision required: No.
