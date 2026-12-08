# Tools

[Project map](../README.md) · [Current State](../Current%20State/README.md)

## Run and reproduce

```matlab

addpath('PROJECT/Tools');

reproduceScenario('reducedQ_R1');

```

The six 30 November Q/R specifications live under Development/Sensing and Estimation/Scenarios and reproduce the pinned pre-portable implementation at commit 56c1c75. The public portable core excludes the local 14-corner scenario. `restaurarLazoReferencia14` extracts the old package into a temporary directory, requiring full Git history. Runtime outputs go to Current State/Resultados, outside the published evidence.

`runHistoricalScenario('complete_loop_33')` restores the old code package from a clean Git source revision into a temporary directory. It preserves that run's original block versions and restores the previous MATLAB path afterwards. This avoids complete duplicated legacy packages. Full Git history is required for restoration.

`reproduce_run('V12_35_3D.m',outputDirectory)` reconstructs a recorded V9–V12 source from Development/minor improvements/Recorded Runs and disables autoplay only in the temporary run copy.

## Rendering and analysis

`renderizarCircuito14(historyFile,videoFile)` exports saved 14-corner histories using MATLAB VideoWriter. It does not repeat the simulation. The analysis scripts retain their historical inputs for same-measurement Q replay and departure diagnosis. Recorded older renderer sources are referenced from Tools/Provenance instead of copied into Results.

## Verify the publication

```bash

python PROJECT/Tools/verify_project.py

python PROJECT/Tools/reconstruct_historical.py --verify-all

```

The first command checks the five areas, local links, recorded evidence, gallery, reconstruction and source-only policy. The second verifies 25 byte-identical historical code reconstructions. MATLAB runtime reproduction is recorded separately in Results/Complete Loop/Selected_14_2026_11_30.

## Source-only publication

Native teaching `.mlx` documents and exercise prose are excluded. The project-authored base-code README is navigation only; genuine code-cell comments are retained. One-way prose fingerprints detect previous mistakes where teaching paragraphs were converted into MATLAB comments. Generated `*_local.m` reconstructions and runtime outputs are ignored.

Old verification reports describe the historical clean source snapshot, under Tools/Provenance. They are not silently relabelled as checks of a newer Current State. Current checks are reported by verify_project.py.

`compararCircuito14SinESC` reproduces the 1 December synchronized comparison: direct-state ABS/TC without ESC versus the selected current complete loop, then renders both with native MATLAB VideoWriter.

The current native Live Script exception is limited to the project-authored `Current State/FS_Horacio.mlx`, checked by exact SHA-256 and extracted-text fingerprints. No teacher Live Script is permitted. The new core scenario contract is documented in its README; old reproduction tools do not claim to execute the excluded new scenario.

## Reproduce the 33-corner covariance / ESC V3 campaigns

`runESC33Trial(version,qSigma,rSigma,outputDirectory,seed)` accepts `selective`, `motor_cut` or `V3`, a five-component Q vector and a two-component R vector before squaring. It supplies the retained 33-corner geometry/profile to the public FS_Horacio core and assembles controller variants in a temporary directory. Since the 8 December selection of V3, the `selective` and `motor_cut` alternatives explicitly restore their historical fixed-threshold sources from Git revision `4be71dceff196cda5599d51289e47b6e5c0743a3`; complete Git history is required. This prevents a Current State promotion from changing the recorded alternatives. Default horizon is 600 s; an optional sixth argument sets a shorter horizon for wiring checks. It restores the path and removes the temporary package on return. No teaching Live Script or native experimental package is added to the repository.

The helper produces numerical results, not MP4s. [Matched settings and recorded evidence](../Results/Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md) and [intermediate covariance campaign specifications](../Results/Supporting%20Systems/Covariance_33_2026_12_06/README.md) identify each version. The native output filename still says Circuito14 even for an external 33-corner route; inspect the saved geometry rather than inferring the route from the filename.

`runESC33Trial` uses the physical plant of the checkout in which it runs. The historical controller pin preserves fixed versus V3 control variants; it does not undo a physical-model update. Exact reproduction of the 6 December recorded plant uses revision `fe589cc5628d70ab50ef3d19c40eb52110ad2dc7`, identified on that result page. Current-checkout runs are separately identified as new verifications.

## Final submission check

Run python PROJECT/Tools/verify_final_delivery.py for report/source/presentation hashes, 38 slides with ten embedded MP4s and at most one per slide, the latest ABS crop, the last gallery validation, recorded metrics and eleven byte-identical runtime source files. This is also part of verify_project.py. No simulation is repeated by packaging checks.
