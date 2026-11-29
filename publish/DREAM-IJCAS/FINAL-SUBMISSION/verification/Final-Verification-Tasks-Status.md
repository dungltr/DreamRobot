# Final-Verification-Tasks-Status.md — T01–T13

**Date:** 2026-11-28. **Snapshot:** `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e`.

| ID | Trạng thái | Vị trí sửa / bằng chứng | Vấn đề còn lại |
|---|---|---|---|
| T01 | PASS | `DREAM-IJCAS.tex` (score fallback sentence near line 227); `Algorithm-Implementation-Audit.md` WP2-005 | none |
| T02 | PASS | `DREAM-IJCAS.tex` (sentinel + decoder boundary, lines ~122/173); WP2-001–004 | sentinel for ROS recorder documented; offline decoder convention documented |
| T03 | PASS | `ESM_1.tex` "Eligibility of the clean-world hybrid comparisons"; `evidence/comparator-config.csv` | none (no new numbers) |
| T04 | PASS | `DREAM-IJCAS.tex` (line ~281 + Algorithm 2 + prose line ~285); WP2-006 | none |
| T05 | PASS (finding) | `Environment-and-Dependencies.md`: **no LICENSE at snapshot**; no original env manifest | license UNVERIFIED/ABSENT; original benchmark environment UNVERIFIED |
| T06 | PASS | `Final-Verification-Report.md`, `Algorithm-Implementation-Audit.md` statuses synchronized | none |
| T07 | PASS | `Artifact-Manifest.csv` regenerated: 40 tables + 10 figures with input/output/parameters/evidence filled or explicitly N/A/UNVERIFIED | none (full regeneration of experiments not performed; noted) |
| T08 | PASS | `Figure-Verification.md` + `SHA256-Final.txt`: canonical set = `figures/`; root-level legacy duplicates identified | author to remove/reconcile legacy duplicates in the final ZIP |
| T09 | BLOCKED | `Figure-Verification.md` | no original vector exports; visual print-quality review not possible on this text-only route |
| T10 | PASS | `bash build.sh`; main 40 pages + ESM 28 pages, zero fatal/undefined/overfull | none |
| T11 | PASS | `verify_refs.py` (29 main / 16 ESM); `SHA256-Final.txt` | none |
| T12 | PREPARED (author confirm) | `Author-Confirmation.md` — AI-use scope checklist and policy links | author must confirm actual scope |
| T13 | PREPARED (author confirm) | `Author-Confirmation.md` — authorship/competing/funding/submission/preprint checklist | author must confirm before submission |

## Conclusion

All P0 technical items (T01–T04, T07, T08, T10, T11) are resolved. Remaining blockers are author-dependent (T12, T13) plus two evidence items (T05 license/env unverified, T09 visual preflight). Overall status: **CONDITIONAL — BLOCKERS REMAIN**.
