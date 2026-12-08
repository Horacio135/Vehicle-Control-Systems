# ESC V3 — speed-dependent activation, 33-corner comparison

[Watch the synchronized side-by-side comparison](https://horacio135.github.io/Vehicle-Control-Systems/#esc-v3-comparison) · [Metrics](Comparison.csv) · [Decision and implementation](../../../Development/Controllers/ESC/README.md#esc-v3-speed-dependent-activation-6-december)

**This paired test shows why speed-dependent ESC activation matters in this scenario:** compared with fixed thresholds, V3 lowers maximum lateral CG error from 6.186 m to 1.494 m and removes CG departures while completing the lap 8.640 s sooner. The result is not a robustness claim across seeds, nor full-body cone-clearance validation.

## Matched conditions

Both runs use the same portable core/plant, 4,908.205 m / 6 m wide / 33-corner route, 40 m/s reference cap, speed planner, Pure Pursuit, sensor-noise settings, seven-state estimator, ABS, TC, seed 1 and 0.002 s step. Both cut all positive motor demand while any selective ESC brake remains applied, including its release tail. Both retain a ±3° steering-correction limit and the same predictor and brake-feasibility gate.

```matlab
Q = diag([0.02 0.02 0.0001 0.01 0.01].^2);
R = diag([0.85 0.85].^2);
```

GPS measurement noise remains 0.5 m per axis. The first two Q terms describe position-process uncertainty, not GPS measurement noise. A common seed preserves the random-number sequence; once trajectories differ, the resulting sensor readings differ too.

| Metric | Fixed thresholds + motor cut | V3 variable thresholds + motor cut |
|---|---:|---:|
| Completion | Yes | Yes |
| Lap time [s] | 207.552 | 198.912 |
| Maximum lateral CG error [m] | 6.186 | 1.494 |
| CG samples outside ±3 m [%] | 1.241 | 0 |
| Position-estimation RMSE [m] | 0.330 | 0.205 |
| ESC steering intervention [s] | 66.790 | 135.286 |
| ESC selective braking [s] | 37.312 | 43.410 |

The fixed case completes with excursions. V3 increases intervention time while reducing the observed departures. This illustrates a change in closed-loop behaviour; it does not prove that more intervention is always better. The final body footprint and cone contacts have not been independently checked.

## What changed

The fixed case activates above 0.15 rad/s yaw-rate error or 5° sideslip-reference error, releasing below both 0.06 rad/s and 2°. V3 multiplies all four by a speed-dependent factor: 1 below 30 km/h; `0.1 + 0.9*((120-v)/90)^2` from 30 to 120 km/h; 0.1 thereafter. Speed is the controller's filtered estimated longitudinal speed. No true plant state is used. At 120 km/h, entry becomes 0.015 rad/s or 0.5°, with release below both 0.006 rad/s and 0.2°.

This changes ESC activation/hysteresis, not the ±3° steering amplitude. Selective braking still requires an active ESC, no viable steering candidate and residual requested yaw moment above 30 N·m. The earlier steering-only/braking arbitration was not replaced by a direct speed threshold.

The physical plant, estimator algorithm, sensor noise and selected `Current State` files were not edited. V3 is a separate experimental implementation.

## Evidence and video timing

| Case | Recording | Saved history | Summary |
|---|---|---|---|
| Fixed | [MP4, encoded x2](Fixed__Simulation_2D.mp4) | [MAT](Fixed__History.mat) | [JSON](Fixed__Summary.json) |
| V3 | [MP4, encoded x1](V3__Simulation_2D.mp4) | [MAT](V3__History.mat) | [JSON](V3__Summary.json) |

The gallery places these two players side by side and offers a shared simulation-time clock. It plays the x2 fixed source at media rate 0.5 and the x1 V3 source at 1.0, so both advance at normal simulation speed. On completion a case holds its final pose. Source video labels retain their original encoding factors. Published H.264 copies preserve frame resolution and timing; local MATLAB originals remain unchanged. [Media hashes and timing](Media_Verification.json).

[Replay audit](Replay_Audit.json): the histories first differ at 2.966 s. Replaying the first 30 s of V3 from stored sensor measurements reproduces its estimator output, final forces and steering exactly (maximum difference zero). At 118.38 km/h the applied entry thresholds are about 0.01504 rad/s and 0.501°. These checks establish correct source/data association, not universal controller correctness.

## Reproduce

To reproduce the **original recorded plant and outcomes**, use [revision fe589cc](https://github.com/Horacio135/Vehicle-Control-Systems/tree/fe589cc5628d70ab50ef3d19c40eb52110ad2dc7), before the 7 December physical correction. Running the following commands on a newer checkout uses that checkout's physical model and is a new verification, not an exact replay of these old lap metrics. From the chosen repository root in MATLAB R2026a:

```matlab
addpath(fullfile(pwd,'PROJECT','Tools'));
q = [0.02 0.02 0.0001 0.01 0.01];
r = [0.85 0.85];
runESC33Trial('motor_cut',q,r,fullfile(pwd,'local_runs','fixed'),1);
runESC33Trial('V3',q,r,fullfile(pwd,'local_runs','V3'),1);
```

The helper assembles a temporary package from the unchanged public portable core and the experimental controller sources, restores the MATLAB path and removes its temporary code on exit. It generates numerical results, not videos. The native output MAT retains its historical `Circuito14_lazo_completo.mat` filename even when the supplied route has 33 corners; the geometry and assertions identify the route.

## Subsequent selection — 8 December

The user subsequently selected V3 and this Q/R for Current State. This page remains the original matched 6 December experiment, including its recorded plant and outcomes. Promotion does not make its old MP4 a rerun of the latest plant. [Selected defaults and separate verification](../../Complete%20Loop/Selection_V3_2026_12_08/README.md).
