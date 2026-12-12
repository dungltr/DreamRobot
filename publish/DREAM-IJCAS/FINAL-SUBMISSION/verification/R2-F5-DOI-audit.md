# R2 — F5: DOI and metadata audit

**Date:** 2026-12-12. **Sources:** Crossref REST API + `https://doi.org/` resolver
(and publisher pages for CEUR-WS / CMU report / dataset URL).

## Structural fixes

- `DOI-Audit.csv` `miskowicz2016`: the `verdict`/`status` field contained unquoted
  commas, splitting the row into six columns. Re-quoted so every row has the
  expected five columns.
- `DOI-Audit.csv` `heemels2012`: type corrected `journal` → `conf` (Proc. 51st
  IEEE CDC, 2012).

## Resolutions

- 27 DOIs resolved via Crossref and doi.org; metadata (title, authors, year,
  venue, volume/issue/page, type) recorded in `R2-F5-DOI-resolved.csv`. All match
  the manuscript bibliography entries. Access-blocked (publisher 403) but Crossref
  OK: `labbe2019`, `furgale2010`, `douglas1973`, `elmeleegy2009`. Resolver timeout
  (Crossref OK): `liu2023`.
- `le2019dream` (CEUR-WS) and `intelradish` (dataset) URLs return HTTP 200; they
  carry no DOI (as expected).
- `coulter1992` is a CMU technical report ID (no DOI).
- `miskowicz2016` (book, *Event-Based Control and Signal Processing*, CRC Press):
  candidate DOI `10.1201/b19013` confirmed by Crossref (reference-book, editor
  Miskowicz, ISBN 9781315215075, online 2018-09-03). DOI added to the manuscript
  `\bibitem{miskowicz2016}`; the printed citation year 2016 is kept unchanged.

## Applied changes

- `DREAM-IJCAS.tex`: `\bibitem{miskowicz2016}` now carries
  `\DreamDOI{10.1201/b19013}.`
- `DOI-Audit.csv`: statuses now `verified`/`confirmed`/`URL verified`/`no DOI …`;
  no unreasonable pending remains.
