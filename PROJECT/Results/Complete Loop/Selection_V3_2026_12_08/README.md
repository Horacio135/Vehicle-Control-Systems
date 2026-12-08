# Selected ESC V3 and Q/R — 8 December 2026

[Current State](../../../Current%20State/README.md) · [Original matched V3 experiment](../../Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md) · [Verification](Verification.json)

The user selected the latest speed-dependent ESC V3 with the positive motor-demand cut during selective braking, together with the last successful V3 full-loop calibration:

```matlab
Q = diag([0.02 0.02 0.0001 0.01 0.01].^2);
R = diag([0.85 0.85].^2);
```

Q corresponds to [X Y psi vx vy]; the vectors are squared. Generated GPS noise remains 0.5 m per axis. The estimator algorithm, sensor model, physical equations and nominal longitudinal/lateral controllers are unchanged by this selection. The ±3-degree ESC correction, steering-first predictor and selective-brake gate remain unchanged; speed-dependent entry/release thresholds and motor cut are selected as a unit.

## New verification with the latest physical model

The newly assembled Current State was run once on the retained 33-corner / 4,908.205 m / 6 m wide route, 40 m/s reference cap, seed 1, dt=0.002 s, with sensors/EKF and ABS/TC/ESC on. The caller supplied **no Q/R overrides**, so this verifies actual core defaults. Positive motor requests were verified absent whenever an ESC brake remained applied.

| Metric | Selected defaults, latest plant |
|---|---:|
| Completion | Yes |
| Lap time | 201.742 s |
| Maximum absolute CG path error | 3.8102 m |
| CG samples outside the ±3 m corridor | 0.5363% |
| Position-estimation RMSE | 0.2041 m |
| ESC selective braking | 43.400 s |
| ESC steering intervention | 132.224 s |

**A completed lap is not a fully contained lap.** This new run has brief corridor departures and does not establish full-body clearance or robustness across seeds. The selected values are retained as requested; no automatic retuning was performed after observing these excursions. [Full numerical summary](Summary.json).

The 6 December matched experiment completed in 198.912 s with 1.494 m maximum CG error and no CG departures, using its recorded plant version. The physical block received a later locked-contact force-direction correction on 7 December. Therefore that older successful recording must not be relabelled as the new assembled-default verification. No video or figure was generated for this selection check.

## Preservation and reproduction

The former portable package is preserved at [Git revision 4be71dc](https://github.com/Horacio135/Vehicle-Control-Systems/tree/4be71dceff196cda5599d51289e47b6e5c0743a3/PROJECT/Current%20State), with local code/package snapshots archived before synchronization. [Selection metadata and source hashes](Selection.json) identify the new code. Historical videos and their Q/R retain their own descriptions.

The complete original verification history is retained in the local results archive. For a numerical reproduction using these values:

```matlab
addpath(fullfile(pwd,'PROJECT','Tools'));
runESC33Trial('V3',[.02 .02 .0001 .01 .01],[.85 .85],fullfile(pwd,'local_runs','selected_V3'),1);
```

That helper supplies explicit Q/R for reproducibility; the recorded selection verification additionally checked the defaults without overrides. Historical `selective` and `motor_cut` alternatives restore their fixed-threshold sources from the pre-selection Git revision instead of inheriting V3 accidentally. This selection updates configuration, not the academic validation scope.
