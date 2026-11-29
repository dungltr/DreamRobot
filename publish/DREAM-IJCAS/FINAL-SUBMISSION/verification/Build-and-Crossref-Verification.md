# Build-and-Crossref-Verification.md — WP5

**Date:** 2026-11-28.

## Build environment

- Engine: pdfTeX / TeX Live 2023 (`pdflatex`, LaTeX2e <2023-11-01>).
- Workflow: `bash build.sh` → `latexmk -pdf -interaction=nonstopmode -halt-on-error DREAM-IJCAS.tex`, then `ESM_1.tex`, then `python3 verify_refs.py`.
- Class: `sn-jnl.cls` (author-supplied, unchanged), `pdflatex,sn-basic` author–year.

## Result

| Check | Main | ESM |
|---|---:|---:|
| Pages | 39 | 27 |
| Tables | 12 | 28 |
| Figures | 6 | 1 |
| Numbered equations | 13 | 0 |
| Algorithms | 2 | 0 |
| References | 30 | 7 |
| LaTeX errors | 0 | 0 |
| Undefined references/citations | 0 | 0 |
| Overfull boxes | 0 | 0 |
| Literal `??` in extracted PDF text | 0 | 0 |

- `verify_refs.py`: 29 distinct external labels used in main, 15 in ESM, plus all declared maps; result `All external-reference numbers agree with the companion document.`
- Underfull box warnings remain (40 main / 62 ESM) — nonfatal, environment/pagination dependent; no content loss.

## Cross-reference specifics checked

- Every `\DreamExternalRef{...}` label in both sources is declared and matches the companion numbering (verify_refs pass).
- Bibliography key↔citation consistency: 30 main + 7 ESM entries; ESM 7 are duplicates of main keys (see `Reference-Audit.csv`).
- No `??`, no unresolved `\ref`/`\cite`, no multiply-defined labels in either log.

## Artifacts

- `DREAM-IJCAS.pdf` (39 pages), `ESM_1.pdf` (27 pages) rebuilt locally.
- Logs: `DREAM-IJCAS.log`, `ESM_1.log`.
