# Figure-Verification.md — A.4 (P1-7)

**Status summary.** The `figures/` PDFs are the recovered graphics already carried in the package; none has been independently confirmed as the original vector/plot export from the author's figure source. The table below records each figure, its manuscript caption, the candidate generating script when one exists in the repository, and whether it was re-run in this pass.

**Convention.** Figure numbers below are the compiled main-text numbers; `fig*_*.pdf` are the physical asset filenames. "Re-run?" = "No" means the file was not regenerated or re-plotted here; the entry remains an inventory item, not a verification of pixel/vector identity.

| Fig | Asset(s) | Caption (abridged) | Candidate source script | Re-run? | Notes / remaining action |
|---|---|---|---|---|---|
| 1 | `fig2_linearity.pdf` | Path linearity for near-collinear vs curved point cloud | `make_figures.py` (writes `fig2_linearity.pdf`) | No | Script present; no original export verified. Check font/legend and the `q≈3.0 rad` annotation. |
| 2 | `fig1_Architecture_new.pdf` | ROS 2 node/topic architecture | `make_figures.py` (writes `fig1_architecture.pdf`, not the `_new` filename) | No | Asset name differs from the script output; treat as recovered. Verify node/topic text against `dream_sampler_node.py`/`recovery_controller.cpp` and regenerate from source if possible. |
| 3 | `fig3_reconstruction.pdf`, `fig7_landmarks.pdf`, `fig8_return_path.pdf` | World C diagnostics: heading reconstruction, raw landmark placement, position-only replay | `make_figures.py` (only `fig3_reconstruction.pdf`); no identified script for `fig7`/`fig8` in the three figure scripts | No | Panels (b)/(c) sources not found in the header of the three make-* scripts. Verify odometry reference and raw-count labels. |
| 4 | `fig5_tradeoff.pdf`, `fig4_sweep.pdf` | Threshold response: return-path deviation and sampler count | `make_figures.py` (only `fig4_sweep.pdf`); `benchmark_pareto.py` is a likely source for `fig5_tradeoff.pdf` | No | Verify numeric vs categorical axes and legend (grid nondominance). |
| 5 | `fig10_pareto.pdf` | Geometric threshold sweep and nondominated points | `benchmark_pareto.py` (likely source) | No | Verify Pareto legend and start-marker overlap. |
| 6 | `fig9_corridor_demo.pdf` | Corridor demonstration (Auto 4): deterministic kinematic reproduction | `make_corridor_figure.py` | No | Verify start marker, mode label, and kinematic/physics distinction. |
| S1 (ESM) | `fig_noise_sweep_2state.pdf` | Noise sweep (two-state success fraction) | `make_noise_sweep_figure.py` | No | Verify noise units ($\sigma_v$, $\sigma_\omega$) and success-fraction y-axis. |

## Not verified

- Original editable/vector source (SVG/AI/TikZ/Matplotlib script with matching parameters and data) is not present for any of the seven figures in this package.
- No figure was regenerated in this pass to avoid introducing new artwork or changing reported data without author approval.
- The recovered PDFs should be replaced with author-verified originals before production; until then they are placeholders, not confirmed print-quality artwork.

## Asset provenance and duplicate-set note

- The compiled PDF resolves `\graphicspath{{figures/}{./}}`, so it uses the `figures/` copies (dated 2026-11-26 21:26) as the canonical 10 assets.
- A second, older set of the same 10 filenames exists at the package root; every one of those differs in SHA-256 from its `figures/` counterpart (full digests in `SHA256-Verification.txt`). These root-level copies are legacy duplicates that are not used by the build and should be removed from the final submission ZIP or reconciled by the author.
- No original vector/plot export has been located or verified for any asset; the recovered PDFs remain placeholders pending author-supplied originals or verified re-exports.

## Actions proposed for the author

1. Locate and supply the original plotting scripts and any data they read (or the editable vector exports).
2. Regenerate `fig1_Architecture_new.pdf` from the current ROS 2 graph and confirm every node/topic label.
3. For Figs 3–5, re-run the corresponding benchmark/make scripts against the pinned snapshot and confirm axis units, legends and markers.
4. Confirm IJCAS artwork requirements (vector, font embedding, minimum resolution/width) for all seven figures.
