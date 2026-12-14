# Figure-Provenance-Map — DREAM–IJCAS (V5.1)

Post-freeze figure provenance supplement. It links each numbered manuscript
figure/panel to its inserted PDF, its generator or reproduction script, its
input/backing data, and the recorded output hash. Compiled read-only from the
frozen TeX `\includegraphics`, the Figure Audit records, `git` blob checks and
SHA-256 of the current PDF files. No figure was regenerated and no script with
side effects was executed in this pass.

Numbering: the manuscript has **7 numbered figures** (Fig. 1–5 in the main text,
S1–S2 in the ESM) realized by **10 inserted PDF files** (Fig. 3 = three panels,
Fig. S2 = two panels).

- Figure audit commit (scripts/evidence): `0758ff117da8afeeb264a69202a7599e0af93eee`
- Pinned data/script snapshot for regeneration: `bb8e9d3c31ddf74e57943d87901be593f2fd40d0`
- Physics archive for Fig. 5: `a2a59b1dbfecf0baa6a7110c8f055543df1eaeb1` (execution `e8916e93882a1ad9e1d7443679a5373505750801`)

Columns: `figure_id | manuscript_pdf_name | generator_path | generator_commit | generator_role | data_path | data_commit | source_git_blob_sha1 | backing_path | output_sha256 | evidence_link | verification_level | limitations`.

| figure_id | manuscript_pdf_name | generator_path | generator_commit | generator_role | data_path | data_commit | source_git_blob_sha1 | backing_path | output_sha256 | evidence_link | verification_level | limitations |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Fig 1 | `fig2_linearity.pdf` | `make_figures.py` (analytic linearity) | `bb8e9d3c…` | reproduction script (analytic-numeric) | N/A (illustrative) | N/A | N/A | `fig1_illustrative_points.csv` | `7c3184fb7f265b1833e689ce654600d174482a959d0caa3306e92bfb22cb661d` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | Illustrative point clouds, not experimental data. |
| Fig 2 | `fig1_Architecture_new2.pdf` | NOT_ESTABLISHED | N/A | author-supplied figure | N/A | N/A | N/A | N/A | `57b227bcb9a8579eaa91667f718c46c511164fd89941a86e8381ea620870459d` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | PARTIAL | Exact TikZ source unresolved; `source_data/Architecture_earlier_reference.tex` is a legacy reference, not the exact source of this PDF. |
| Fig 3a | `fig3_reconstruction.pdf` | `make_figures.py` / `render_verified_backing.py` | `bb8e9d3c…` / `0758ff1…` | reproduction script (offline heading from recorded angular-rate odometry) | `bench_data/odom_C.csv` | `bb8e9d3c…` | `fc7cc29f4c5b305ed103dad6b149d58693ff4913` | `fig3a_heading.csv`; `fig3_landmark_exact.csv` | `9ce28abc6b9683cb5efe5cbd44f00655dcb6fbd564df3ad081447957ee4f80c2` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | Dense World-C display coordinates use a 1e-6-unit transport (all samples, no resampling); not physics GT. |
| Fig 3b | `fig7_landmarks.pdf` | `make_figures.py` / `render_verified_backing.py` | `bb8e9d3c…` / `0758ff1…` | reproduction script (offline raw landmark selection) | `bench_data/odom_C.csv` | `bb8e9d3c…` | `fc7cc29f4c5b305ed103dad6b149d58693ff4913` | `fig3b_recorded_positions.csv`; `fig3_landmark_exact.csv` | `da75f00fb80087553b37aa64d89d81f160b8d78c261bb24592aada2fe60c88ea` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | Offline selection only; not physics GT. |
| Fig 3c | `fig8_return_path.pdf` | `make_figures.py::_replay_path_closed_loop` / `render_verified_backing.py` | `bb8e9d3c…` / `0758ff1…` | reproduction script (offline position-only kinematic return) | `bench_data/odom_C.csv` | `bb8e9d3c…` | `fc7cc29f4c5b305ed103dad6b149d58693ff4913` | `fig3b_recorded_positions.csv`; `fig3c_kinematic_return.csv` | `2116449ecfc99f7c483f1c008df13080940e78f67d8143500821a00ef365450d` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | Kinematic replay from exact knots; not physics GT. |
| Fig 4 | `fig10_pareto.pdf` | `benchmark_pareto.py` (0.2 s hybrid spacing) / `render_verified_backing.py` | `bb8e9d3c…` / `0758ff1…` | reproduction script (offline computation) | `bench_data/odom_B.csv`; `bench_data/odom_C.csv` | `bb8e9d3c…` | `b886ee6305c3f0a43b6f41bb5c432f9c09e92f87`; `fc7cc29f4c5b305ed103dad6b149d58693ff4913` | `fig4_pareto.csv`; `fig4_nondominated.csv` | `1a2d33046ee6152318d9f6e2265a33a77e410a8899555cbd2fe081ed82f627c8` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | 74 points recomputed via independent port; standard nondominance filter. |
| Fig 5 | `fig9_corridor_groundtruth.pdf` | `Figures/DREAM-Figure-Audit/scripts/plot_corridor_groundtruth.py` | `0758ff1…` | reproduction script (archived raw Gazebo physics plot; no simulation) | `bench_data/gazebo_physics/campaign_20261210T170000Z/auto4/run01/gt.log.gz` | `a2a59b1d…` | `90b532a4454f47b0af48b32d0ea5883810c38718` | `fig5_world_pose.csv`; `source_data/auto4_run01_gt.log.gz` | `1a1f1fe126e133b6716230516be5dd675a0d10b5a9e2c26e4247d3a5d7b361b4` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | RECOMPUTED_FROM_ARCHIVE | 13,769 world poses verified (blob + endpoint 0.05548 m); split at max x is a display rule, not a vision-loss timestamp. |
| Fig S1 | `fig_noise_sweep_2state.pdf` | `benchmark_sensitivity.py` / `benchmark_m5_noise.py` / `make_noise_sweep_figure.py` | `bb8e9d3c…` | reproduction script (offline two-state Monte Carlo) | `bench_data/odom_A.csv`; `odom_B.csv`; `odom_C.csv` | `bb8e9d3c…` | `8a692f9e736a99cdc20315c5127b970279097f97`; `b886ee6305c3f0a43b6f41bb5c432f9c09e92f87`; `fc7cc29f4c5b305ed103dad6b149d58693ff4913` | `figS1_noise.csv` | `551de282f4946513316f70f9d36946fbfa9fd8c11f42e2a7a7d6d9ae833af183` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | 1,200 runs independent port; zero exclusions; ESM rates match. |
| Fig S2a | `fig5_tradeoff.pdf` | `benchmark_return_safety.py` / `render_verified_backing.py` | `bb8e9d3c…` / `0758ff1…` | reproduction script (offline kinematic replay) | `bench_data/odom_A.csv`; `odom_B.csv`; `odom_C.csv` | `bb8e9d3c…` | (see S1 source SHAs) | `figS2_threshold.csv` | `0b7ad91c36b3bcb58b6e4dc8d4ae10bd6b8c759ad560c3394e40dc60711172be` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | 15 settings recomputed via independent port. |
| Fig S2b | `fig4_sweep.pdf` | `dream_sampler` / `render_verified_backing.py` | `bb8e9d3c…` / `0758ff1…` | reproduction script (offline sampler threshold sweep) | `bench_data/odom_A.csv`; `odom_B.csv`; `odom_C.csv` | `bb8e9d3c…` | (see S1 source SHAs) | `figS2_threshold.csv` | `62a93fb2ce68e5b08e0aaf1fa363e63d0e98abfbdd27539dcb19880262dc0713` | `Figures/DREAM-Figure-Audit/evidence/FIGURE-PROVENANCE.csv` | CROSS_CHECKED | 15 settings; counts match Table S3. |

## Notes

- Fig. 5 current generator: `plot_corridor_groundtruth.py` reads the archived
  Auto-4 `gt.log.gz` (blob `90b532a4…` at `a2a59b1…`), asserts 13,769 samples and
  the last recorded distance 0.05548 m, and writes `fig9_corridor_groundtruth.pdf`.
  The three root-level `make_corridor_figure*.py` scripts are **historical
  kinematic/illustration** scripts that write `fig9_corridor_demo*.pdf`; they are
  retained and are **not** the current Fig. 5 generator.
- Source Git blob SHA-1 identifiers refer to Git objects at the cited data
  snapshots and are distinct from SHA-256 fingerprints of rendered PDF bytes.
  No exact byte-identical figure regeneration is asserted solely on the basis
  of a matching source identifier.
- All 10 inserted PDFs are present in `publish/DREAM-IJCAS/figures/` and their
  SHA-256 values match the Figure Audit `FIGURE-PROVENANCE.csv`.
