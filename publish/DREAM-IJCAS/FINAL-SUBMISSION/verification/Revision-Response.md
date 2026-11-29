# DREAM-IJCAS — Final V6: Point-by-point revision report

**Basis:** `DREAM-IJCAS.tex` and `ESM_1.tex` (main 39 pages, ESM 27 pages) after the V5 pass and the V6 acceptance review of 28 November 2026. Both documents use the supplied, unchanged `sn-jnl.cls`, `sn-basic` author–year style. This is a working author response, not a claim of a journal decision. No experiments were added or rerun.

## Summary and decision

Both documents compile independently from clean source. V6 applies the author's confirmed metadata: **no funding**, **no competing interests**, **single author**, **not submitted to another journal**, and **no arXiv preprint posted**. A short, truthful AI-assisted statement has been restored; the author must still confirm the actual scope of AI use. The previously open source/data checks are recorded with snapshot-equivalent evidence (corner tolerance, Auto mapping, controller slowdown, and the repeated temporal maxima at trace/realization level); the executable audit script, its run log, full SHA-256 digests and the two non-matching diff patches are now delivered. References were re-checked against Crossref: **27 unique DOIs** resolve and the `khelloufi2020` page range was corrected. Figures were text-label checked; visual-only items remain. **Conditional readiness:** author confirmation of the AI-disclosure scope, replacement of the recovered figures with verified originals, a visual print-quality review, and the final cover letter/ZIP. The public repository README has now been updated (documentation commit `e177076`).

## P0 — Response to each comment

| ID | Status | Revision and remaining action |
|---|---|---|
| P0-1 | Resolved | Original Research label and ESM target-journal line removed. Funding is author-confirmed as no funding and reads `The author received no funding for this research.` Competing interests are author-confirmed as none, and author contributions state Trung-Dung Le as sole contributor. |
| P0-2 | Addressed in text | Introduction, contribution 3 and system model now distinguish closed-loop position feedback from the separate open-loop time-replay diagnostic. S2 explicitly lists v, T and heading consumers. The available S4.1 description says angular command is proportional to heading error; it does not establish direct replay of stored omega, so omega remains a recorded legacy field rather than an asserted direct decoder input. Verify its precise role against implementation. |
| P0-3 | Addressed — author verification | Author verified in `benchmark_m9_corner_sweep.py`: the `+sagitta 0.90` column is `sagitta_cap(..., 0.10)`, i.e. a 0.10~m perpendicular-deviation cap. Caption and methods now state 0.10~m. |
| P0-4 | Addressed — author verification | Author reports mapping taken from `recovery_dashboard_gui.py` (header and `_control_waypoint`/`_control_trajectory` dispatch): Auto 1 turn-then-drive fixed 0.08 m/s; Auto 2 turn-then-drive 0.05/0.15 m/s; Auto 3 quintic-spline fixed 0.086 m/s; Auto 4 quintic-spline 0.04–0.086/0.20 m/s. Main text updated. |
| P0-5 | Addressed | Table 12 now labels Centre–wall margin (m); Table 3 remains a footprint gap. |
| P0-6 | Addressed | Table 2 now reports N_b, N_d, DR only. All six clean PE_OL values are moved into text immediately following Table S16; noisy S16 values unchanged. The clean–noisy difference remains unexplained, and is not used to support the headline. |
| P0-7 | Addressed | World B six sweeps and World C one sweep described as selected path-trigger examples, not exhaustive lists. |
| P0-8 | Resolved (evidence recorded) | Table 9 and S20 maxima are now recorded per trace/realization in `Temporal-Maxima-Audit.csv` with argmax sample/time and enclosing retained-landmark interval. Table 9: $e_s=0.001158833097$ m and $e_v=0.053150752159$ m/s in the shared first interval (0,5) for the four speed-augmented triggers. S20: five oscillatory families have identical per-trace maxima $0.070395073670$ m (mean 0.070); figure-eight mean is 0.051702627021 m (displayed 0.052). See `Temporal-Maxima-Verification.md`. |
| P0-9 | Partial — AI scope pending author | Author confirms the manuscript has not been submitted to another journal and no arXiv preprint has been posted; no false preprint or exclusivity claim is made. A short AI-assisted statement (Perplexity and ChatGPT, drafting/revision/reference/math checks) has been restored; the author must still confirm the actual scope of use before final submission. |
| P0-10 | Addressed | Same raw count across repeats stated (9/26/33; 2/8/3); selected CSV filenames retained. No unsupported claim of equal reconstruction or recovery across all repeats or prespecified trace selection. |
| P0-11 | Resolved (repo/SHA verified) | Repo is publicly reachable; commit `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e` exists (tag `dream-ieee-revision-v35`). Of 15 checked files, 13 are byte-identical between the snapshot and the local working tree; `benchmark_pareto.py` and `run_gazebo_benchmark.py` differ only in unrelated code (figure styling / per-run CSV export). See `GitHub-Verification.md`. |

## P1 — Scientific quality and presentation

| ID | Status | Revision |
|---|---|---|
| P1-1 | Partial | Trimmed repeated caveats and corner-sweep discussion, removed repeated table/section locators when redundant, moved raw-count inventory to ESM, merged three limitation items. Page totals remain 39/27. The requested 15–20% cut was not achieved; avoid deleting essential method/protocol limitations just to reach a target. |
| P1-2 | Addressed | Section 7.2 links the only nondominated DREAM operating point tau=0.90 to contact in 4/9 corner configurations; tau=0.98 is dominated in the sampled count–geometry grid. |
| P1-3 | Addressed | Clean World C improvement 1.7x now juxtaposed with 30-run noisy path-only vs dual mean ratio ~1.09x; explicitly distinguishes the dual-minus-sweep-abs paired CI containing zero. |
| P1-4 | Addressed in reporting; rationale open | Section 5 gives the study-specific 30 and 50 run allocations; no cost or power-analysis rationale invented. |
| P1-5 | Addressed in part | Period T_s; path length D_path in S19 and timeout; radius rho and eigenvalue association in proof; Q1 (theory); caption clarifies Pareto legend as grid nondominance. T_k interval and T window remain distinct by context. |
| P1-6 | Addressed | Introduction connects reference-record design and feedback scheduling to control engineering and parameter selection without implying a new control law. |
| P1-7 | Partial | Increased displayed size of architecture and nondominated plot to full linewidth; Fig. 1 q annotation and Fig. 4 axis description clarified in caption. Original figure source unavailable, so internal font size, Pareto legend, axis category design and overlapping start marker not redrawn. |
| P1-8 | Addressed — author verification | Raw-output exceptions are in ESM after S9. Algorithm 1 now gives the author-verified near-origin slowdown, with radius 0.4 m and speed-floor parameter 0.02 m/s stated explicitly. Code and offline/deployed equivalence are not independently verified here. |
| P1-9 | Addressed | S23 now refers to prose following S26 for 0.01 and 0.02 rad/s, and to fine sweep S27. No new rows invented. |
| P1-10 | Addressed in part | Added verified Borenstein & Feng (1996), DOI 10.1109/70.544770, systematic differential-drive calibration context, plus future calibration/fusion work. One directly relevant source added instead of adding unverified citations to meet a quota. |
| P1-11 | Addressed | Curvature positive in Lemma, zero case by continuity; radius rho and tangent/normal eigenvalues clarified; Fig. 1 approximate q=3.0 rad. All numbered equations unchanged. |
| P1-12 | Addressed in part | Checked original Robotica article §§3.3.1–3.3.2 and the 0.5/1 Hz test; original also reports 1/2 Hz for another test. Four consecutive yaw angles give three differences; five-field payload confirmed. Reproduction now explicitly tied to one reported configuration. Code-level equivalence remains unestablished. |

## P2

- Checked math source `0.985^2`; unchanged and correct. Removed redundant self-reference to Q1.
- Fig. 4 caption distinguishes numeric axis and category axis; Fig. 5 caption defines the plotted Pareto label. Original figures still need author-side visual refinements.
- Harmonized ESM proceedings style and Liu journal volume/issue format. Main bibliography grows from 29 to 30 with one verified additional reference, ESM stays at 7. All other metadata retained pending comprehensive verification.
- Kept Online Resource references and ESM separate, as this is the IJCAS revision, not the integrated arXiv edition. Build an integrated arXiv source after scientific checks close.

## Targeted external verification

- IJCAS Submission Guidelines: https://link.springer.com/journal/12555/submission-guidelines — author–year citations, alphabetical bibliography, template recommended, editable files; no concurrent journal submission. Do not change to numbered citations solely because template sample uses that option.
- Mulubika & Schreve: https://doi.org/10.1017/S0263574724002145 — original data tuple, four-angle test and experimental sampling frequencies corroborated by publisher full text.
- Borenstein & Feng: https://doi.org/10.1109/70.544770 — verified IEEE record and bibliographic volume 12(6), pp. 869–880.
- Liu et al.: https://doi.org/10.1177/17298806231191606 — publisher title/authors and service-robot scope verified.
- Cordie et al.: https://doi.org/10.3389/frobt.2024.1225297 — publisher title/authors, volume 11 verified.
- Le et al. (2019): https://ceur-ws.org/Vol-2322/ — CEUR proceedings/title confirmed; exact page range not established here.
- Le & Dai (2026): conference programme https://easychair.org/smart-program/ECAI-2026/ corroborates title/authors; secondary index confirms DOI 10.1109/ECAI69016.2026.11613806; full publisher metadata (pages/venue) not independently confirmed. 2020 chapter DOI corroborated by secondary index/ORCID. Do not label all 30 references fully independently verified.

## Mandatory source/data verification (no new experiment needed)

1. **Corner tolerance (P0-3):** verified locally. `benchmark_m9_corner_sweep.py` shows the `+sagitta 0.90` column uses `sagitta_cap(..., 0.10)`; the manuscript caption and methods now state 0.10~m.
2. **Auto mapping (P0-4):** verified locally. `recovery_dashboard_gui.py` (header docstring and `_control_waypoint`/`_control_trajectory` dispatch) establishes the Auto 1–4 mapping; the manuscript corridor section now states it.
3. **Repeated temporal maxima (P0-8):** resolved with snapshot-equivalent evidence. `Temporal-Maxima-Audit.csv` stores each per-trace maximum with argmax sample/time and the enclosing retained-landmark interval; `Temporal-Maxima-Verification.md` documents the method and findings. Table 9: four speed-augmented triggers share the first interval (0,5) with $e_s=0.001158833097$ m and $e_v=0.053150752159$ m/s. S20: five oscillatory families have identical per-trace maxima $0.070395073670$ m (mean 0.070); figure-eight mean is 0.051702627021 m (displayed 0.052).
4. **Slowdown:** verified locally. `recovery_controller.cpp` and the offline benchmark scripts use the same near-origin rule ($v\leftarrow\min(v,\max(0.02, v_{\max}\min(d/0.4,1)))$, $d=\|(\hat x,\hat y)\|$); Algorithm 1 now states it.
5. **Declarations:** Funding is author-confirmed as no funding; competing interests are author-confirmed as none; author contributions state Trung-Dung Le as sole contributor. A short AI-assisted statement has been restored; the author must still confirm the actual scope of AI use.

## V6 technical validation and evidence (local clean build)

- Both documents were built independently with `latexmk -pdf -interaction=nonstopmode -halt-on-error`. `verify_refs.py` passed: 29 distinct used external labels in main, 15 in ESM, plus all declared maps.
- Main 39 pages, ESM 27 pages; zero fatal errors, undefined-reference/citation warnings, overfull boxes or literal `??` in extracted PDF text. Underfull warnings: 40 main, 62 ESM; these are nonfatal and environment-dependent.
- Evidence records delivered: `Temporal-Maxima-Audit.csv`, `temporal_maxima_audit.py`, `Temporal-Maxima-Audit.log`, `Temporal-Maxima-Verification.md`, `GitHub-Verification.md`, `SHA256-Verification.txt`, `benchmark_pareto.patch`, `run_gazebo_benchmark.patch`, `Reference-Audit.csv`, `Figure-Verification.md`, `Artifact-Manifest.csv`.
- Funding was corrected to the author-confirmed statement; a short AI-assisted statement was restored; no table values, numbered equations, algorithms or figures were changed in this pass.
- V6 is the IJCAS journal-specific package, not an integrated arXiv edition. Use the two PDFs independently and do not upload internal notes unless requested.

## V6 reference and figure review

### References

- 30 main + 7 ESM entries were re-checked against Crossref (deduplicated to 30 unique keys; the 7 ESM entries are duplicates of main keys).
- **27 unique DOIs** resolve in Crossref and their volume/issue/pages/year match the printed values; the only numeric correction was `khelloufi2020` (`617--628` → `617--638`).
- DOIs were added to the 20 main and 5 ESM entries that previously lacked one.
- 3 unique entries remain without a DOI: `coulter1992` (CMU technical report; official URL recorded), `miskowicz2016` (edited book; publisher URL recorded, DOI candidate not added pending ISBN confirmation), `le2019dream` (CEUR-WS, no DOI; source URL recorded).
- Full per-entry status, online/issue years and source URLs are in `Reference-Audit.csv`.

### Figures

- Text labels were extracted from all 7 figure PDFs and cross-checked against captions and code. Units (rad/s, m/s, m, s) and panel labels are consistent.
- `fig1_Architecture_new.pdf` node/topic labels (Gazebo Sim, ros\_gz\_bridge, odom sanitizer, dream sampler node, recovery recorder server, recovery controller) match the described architecture.
- The compiled PDF uses the `figures/` copies (the canonical 10 assets). A legacy duplicate set of the same filenames exists at the package root and differs in SHA-256; it is unused by the build and should be removed/reconciled in the final ZIP (see `Figure-Verification.md` and `SHA256-Verification.txt`).
- Visual-only items (font embedding, legend/marker overlap, print clarity) cannot be verified on this text-only route; see `Figure-Verification.md`.

## Targeted metadata check (carried forward from V4)

- CEUR proceedings and original 2019 paper: https://ceur-ws.org/Vol-2322/ and https://ceur-ws.org/Vol-2322/DARLIAP_5.pdf.
- Springer 2020 volume: https://link.springer.com/book/10.1007/978-3-662-62386-2.
- ECAI 2026 programme: https://easychair.org/smart-program/ECAI-2026/; the 1–5 page range is corroborated by DBLP https://dblp.dagstuhl.de/pid/234/2832.html. The publisher's complete DOI record was not independently confirmed in this pass. No speculative bibliography edits.
- Full primary-source metadata audit for all 30 references remains outstanding.
