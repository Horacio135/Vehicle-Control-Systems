# Reproduction and verification tools

[← Project](../README.md) · [Run sources](../Results/Run_Sources/README.md)

## Verify the current complete loop

```bash
python PROJECT/Tools/verify_closed_loop_publication.py
```

The [publication report](closed_loop_publication_checks.json) checks current
artifact hashes, original-source equality, links, recorded metrics and video
coverage. The [MATLAB smoke record](closed_loop_matlab_checks.json) exercises
1,000 steps with both traction and braking modes using the published package.

From MATLAB, run `PROJECT/Tools/verificarLazoPublicado.m` for that short interface
test. Run `PROJECT/Tools/repetirEstimacionQ.m` to replay both Q settings on the
same saved measurements, or `PROJECT/Tools/diagnosticarSalidaRecta.m` to inspect
the straight-line departure chronology. These scripts read the published
histories and write diagnostic reports; they do not modify block internals.

Use [the active MATLAB script](../Current%20State/Integracion_estado_actual.m)
for a complete circuit run. Its generated output is separate from the recorded
evidence. Documentation is English; the current MATLAB source keeps Spanish
identifiers and comments. The localization records below concern older stages.

## Reproduce a simulation

`reproduce_run.m` executes an archived source snapshot and saves full-resolution results. It requires MATLAB, not Python or an existing video.

From the repository root:

```matlab
addpath('PROJECT/Tools');
outputFile = reproduce_run('V12_35_3D.m', fullfile(tempdir,'vehicle_v12'));
```

Autoplay is disabled in a temporary copy only; equations and scenario parameters are unchanged. Historical sources are reconstructed from the shared P2 code and their additions before execution. Scenario figures are created without display, and a complete MAT file is saved. No MP4 is automatically rerendered. The temporary copy remains available for traceability.

## Source-only publication

Original teaching `.mlx` documents must not be committed. The completed longitudinal, bicycle, ACC and tracking sources are consolidated in [base code](../base%20code), without exercise prose or a README. Project-specific auxiliary work is explained separately in [minor improvements](../minor%20improvements/README.md).

```bash
python PROJECT/Tools/verify_source_publication.py
python PROJECT/Tools/reconstruct_historical.py --verify-all
```

The first check enforces the source-only structure and scans MATLAB sources, including reconstructions, for teaching prose disguised as comments. It uses one-way fingerprints of non-code paragraphs; the original prose is not published in the policy file. Genuine code-cell comments are excluded from those fingerprints. The second check verifies byte-identical restoration of all 25 historical snapshots. MATLAB launchers use `reconstruirFuenteHistorica.m` without Python. Generated `*_local.m` files are ignored. The `.additions.m` files contain review fragments, not standalone scripts. Permission to share code is not a licence to redistribute the teaching documents.

## Verify the published archive

```bash
python PROJECT/Tools/verify_publication.py
```

The script and `publication_checks.json` verify local Markdown links, archived hashes, twelve stage pages, source exports and result-data coverage. These are publication checks, not experimental physical validation.

The [MATLAB reproduction record](matlab_reproduction_check.json) confirms that the organized V11 35 m/s snapshot reproduced a 47.680 s lap and 0.775982 m maximum error. Finite states, unchanged sources and timer cleanup were checked. The entire historical collection has not been rerun.

## English-localization checks

The [source-integrity report](localization_source_integrity.json) checks 58 MATLAB source representations against the pre-localization Git revision. Executable non-text tokens are unchanged, and all 22 MLXs retain their cached outputs and media. Comments, explanatory prose and display messages are translated; historical identifiers are retained.

The [MATLAB regression report](english_localization_checks.json) records successful native conversion of all 22 MLXs and exact numerical equality for both V11 and V12 after translation. States, forces, steering, speed references, lateral error, adhesion factors and lock flags match the previous results; timers are cleaned up.
