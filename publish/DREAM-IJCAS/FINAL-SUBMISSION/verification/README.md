# DREAM-IJCAS Final V6 — submission preparation

**Status:** scientifically frozen and conditionally submission-ready. Author-confirmed: **no funding**, **no competing interests**, **single author (Trung-Dung Le)**, **not submitted elsewhere**, **no arXiv preprint posted**. A short, truthful AI-assisted statement is in place (the author must still confirm the actual scope of AI use). References were re-checked against Crossref (**27 unique DOIs**); figures were text-label checked. Evidence for temporal maxima is now delivered as `temporal_maxima_audit.py`, `Temporal-Maxima-Audit.log`, full SHA-256 digests (`SHA256-Verification.txt`) and diff patches for the two non-matching files. Remaining before submission: the AI-disclosure scope confirmation, replacing the recovered figures with verified originals, a visual print-quality review, the public repository README, and the final cover letter/ZIP.

## Project contents

- `DREAM-IJCAS.tex` / `.pdf`: main manuscript, 39 pages, 12 tables, 6 figures, 13 numbered equations, 2 algorithms, 30 references.
- `ESM_1.tex` / `.pdf`: Online Resource 1, 27 pages, 28 tables, 1 figure, 7 references.
- `sn-jnl.cls`: the author-supplied Springer class, unchanged. Both documents use `pdflatex,sn-basic` (author–year). Bibliographies embedded in source.
- `figures/`: recovered PDF graphics; see `Figure-Verification.md`. Replace with verified originals before production.
- `build.sh`, `verify_refs.py`: independent build and companion-reference audit.
- `Revision-Response.md`: synchronized point-by-point response to the review; not an assertion of an editorial decision.
- Verification records (created in this pass, not for journal upload):
  - `temporal_maxima_audit.py` + `Temporal-Maxima-Audit.log` (executable audit + actual run log)
  - `Temporal-Maxima-Audit.csv` + `Temporal-Maxima-Verification.md` (P0-8 evidence)
  - `SHA256-Verification.txt` (full 64-hex digests, snapshot vs local) + `benchmark_pareto.patch` / `run_gazebo_benchmark.patch`
  - `GitHub-Verification.md` (P0-11)
  - `Reference-Audit.csv` (P1-10/P2)
  - `Figure-Verification.md` (P1-7)
  - `Artifact-Manifest.csv` (40 tables + 10 figure assets → script/input mapping)

## Compile

```bash
bash build.sh
```

Overleaf: upload source and figures into a new project, choose pdfLaTeX, select `DREAM-IJCAS.tex` as Main document, and Recompile from scratch. To compile the supplement select `ESM_1.tex`. Run `verify_refs.py` after building both if labels or ordering change. The class is unchanged.

## Author sign-off before upload

- Funding is fixed to "The author received no funding for this research."; competing interests state none; author contributions state Trung-Dung Le as sole contributor. A short AI-assisted statement (Perplexity and ChatGPT, drafting/revision/reference/math checks) has been restored; the author must confirm the actual scope of AI use.
- Confirm submission exclusivity and preprint status again at the moment of submission; neither is claimed in the manuscript beyond what is true.
- Replace the recovered figures with verified originals and review them visually (font, legend/marker overlap, print clarity); reference metadata was re-checked against Crossref and corrected in `Reference-Audit.csv`.
- The public GitHub README has been updated with the manuscript accounting section and a corrected legacy DR value (commit `e177076`); the pinned SHA `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e` remains the benchmark snapshot (see `GitHub-Verification.md`).
- Check IJCAS portal length/fees and required declarations. Official guidance: https://link.springer.com/journal/12555/submission-guidelines.
- Upload main editable source, required class/figures and manuscript PDF as requested, plus `ESM_1.pdf` as Online Resource 1. Do not upload the internal verification records, README, build scripts or audit CSVs unless the journal requests them.
