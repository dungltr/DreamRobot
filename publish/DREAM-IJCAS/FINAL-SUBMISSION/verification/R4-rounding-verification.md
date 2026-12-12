# R4 rounding-candidate verification (Final Submission Guide)

Verified by running the original offline scripts on Ubuntu 22.04 (Python 3.10.12).

## Result

| Candidate | Manuscript | Script output (full) | Verdict |
|---|---|---|---|
| S4(a) κ=3 measured sagitta | 0.049 | delta_meas = 0.0485 (0.0484638516) | **FIX → 0.048** |
| S4(b) κ=1 sinusoidal dev | +0.3% | dev% uses q_th (leading) here; ESM S4(b) uses q_cont (1.0971) → +0.3% | **No change (q_cont correct)** |
| S4(b) κ=2 sinusoidal dev | +0.1% | q_cont-based → +0.1% | **No change** |
| S32 stress path-only chord | 0.191 | e_s(chord) = 0.1905 (0.1904941788) | **FIX → 0.190** |

## Note on S4(b)

`benchmark_speed_profile.py` prints the window "dev%" using the **leading-order**
root (q_th ≈ 1.0954 rad), which gives +0.4%/+0.3% for the sinusoidal κ=1/κ=2 rows.
The manuscript's S4(b) uses the **continuous root** (q_cont ≈ 1.0971 rad) for the
predicted window, giving +0.3%/+0.1% — these are correct and were left unchanged.
The guide's candidate values (+0.234224%/+0.161341%) were not reproduced by the
original script and are therefore treated as not applicable.

Applied: S4(a) 0.049→0.048 and S32 0.191→0.190 (committed in the manuscript .tex,
local-only). No other R4 change.
