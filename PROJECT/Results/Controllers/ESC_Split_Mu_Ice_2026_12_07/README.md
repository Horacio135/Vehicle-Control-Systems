# ESC split-friction ice tests — 7 December 2026

[Watch both comparisons](https://horacio135.github.io/Vehicle-Control-Systems/#esc-tests) · [Controller results](../README.md)

Two direct-state comparisons isolate ESC V3 on/off on a spatial ice patch. Orange is ESC off and blue ESC V3 on. ABS is enabled in all cases; TC settings differ between the two experiments and are identified below. Sensors and estimation are excluded. These are academic simulation results, not experimental tyre identification or proof of general robustness.

## Ice coefficient and contact map

The ice uses **mu = 0.10**, the typical peak coefficient D in the [MathWorks Magic Formula road-condition table](https://www.mathworks.com/help/sdl/ref/tireroadinteractionmagicformula.html), accessed 7 December 2026. This is a representative assumption, not a universal value for ice. Only the per-wheel peak coefficient changes; the project's existing longitudinal shape coefficients and lateral law are retained, so this is not a full ice-tyre calibration.

The road is 4 m wide. Each wheel's global contact position is calculated from the vehicle pose and local wheel coordinates, then tested against the physical patch. The controller does not receive this map or the actual low coefficient: its force-capacity prediction retains nominal dry-road parameters. No noise, estimator retuning, reset or imposed lateral disturbance is used.

## Curve: constant speed reference

[Play](https://horacio135.github.io/Vehicle-Control-Systems/#esc-ice-curve) · [Metrics](Ice_Curve_ESC_Metrics.csv) · [Trajectories](Ice_Curve_ESC_Trajectories.png) · [Wheel forces](Ice_Curve_ESC_Wheel_Forces.png)

A 20 m approach leads into a left-hand 90-degree curve of radius 35 m. Ice covers the outer, right-hand half of the lane between 15 and 65 degrees around the curve. Outside the patch, peak coefficients remain 1.425 at the front and 1.5 at the rear. **ABS and TC are on in both cars.** Pure Pursuit is active throughout. Initial speed and the entire speed reference are 14 m/s (50.4 km/h); no acceleration phase is programmed. Actual speed remains a physical outcome and is not clamped to that reference.

| Maximum / intervention | ESC off | ESC V3 on |
|---|---:|---:|
| Absolute CG path error | 6.344 m | 0.618 m |
| Absolute sideslip | 89.95 degrees | 39.89 degrees |
| Minimum actual speed | 3.48 km/h | 27.53 km/h |
| ESC selective braking | 0 s | 1.432 s |

ESC recovers the car and keeps its sampled rectangular footprint in the corridor, but recovery involves substantial slip and a speed reduction. This is not a constant-actual-speed demonstration or an ideal disturbance rejection result. The ESC-off extreme slip reaches the model's nonnegative longitudinal-speed regularization and should not be read as quantitative spin validation. The 2 x 1.2 m body-corner check, sampled every 20 ms, gives a maximum corner-to-centre distance of 1.690 m with ESC versus a 2 m lane half-width; it is not continuous cone collision detection.

## Straight: initial steering hold, then Pure Pursuit

[Play](https://horacio135.github.io/Vehicle-Control-Systems/#esc-ice-straight-pp30) · [Metrics](Ice_Straight_PP30_ESC_Metrics.csv) · [Trajectories](Ice_Straight_PP30_ESC_Trajectories.png) · [Wheel forces](Ice_Straight_PP30_ESC_Wheel_Forces.png)

Initial speed is 5 m/s, speed reference 35 m/s (126 km/h), maximum requested driving force 7500 N, request rise constant 3 ms, and the unchanged mechanical power ceiling is 60 kW. Requested force is not transmitted force. **TC is off and ABS on in both cars.** The wheels on the right encounter ice between X = 18 and 48 m, Y = -2 to 0 m. The matching left strip, Y = 0 to 2 m, uses **mu = 2.0 as a deliberate high-grip test assumption**, not a sourced road measurement. Outside both strips, the original dry coefficients remain.

Nominal steering is exactly zero for the first 30 m of each car's accumulated CG travel, then the original Pure Pursuit output and 0.5 rad limit resume. The switch is evaluated every 2 ms: ESC off activates tracking at 2.330 s / 30.0358 m; ESC on at 2.364 s / 30.0298 m. This is an individual distance event, not one shared timestamp. ESC steering and selective braking remain available from the beginning. Physical sideslip is never forced to zero.

| Maximum / intervention | ESC off | ESC V3 on |
|---|---:|---:|
| Absolute CG path error | 9.695 m | 0.161 m |
| Absolute sideslip | 89.96 degrees | 1.205 degrees |
| ESC selective braking | 0 s | 1.626 s |

Without ESC the car loses stability despite tracking resuming. With ESC it stays close to the centreline. Both histories last approximately 7 s; reaching the time horizon is not success of the ESC-off manoeuvre. Extreme-spin details have the same model-regularization limits described above.

## Implementation and recording scope

Both tests use the [unchanged four-wheel plant](../../../Current%20State/modeloDinamico.m), [ESC V3](../../../Development/Controllers/ESC/controlESC_V3.m) and the [experimental motor-cut coordinator](../../../Development/Controllers/ESC/controlador_motor_cut.m). Positive engine demand is cut while ESC braking is applied, including brake release. These experimental scenarios do not replace the selected Current State configuration.

The videos were rendered directly from saved histories with MATLAB VideoWriter at normal simulation speed, 25 fps, with one second of final hold. Full-scene and fixed-scale following views share real vehicle poses. Light telemetry traces show complete histories and bold traces show playback progress. The straight video also displays whether Pure Pursuit is enabled in each car. A stream-copy fast-start remux makes both MP4s suitable for web delivery without altering their frames. [Media verification](Media_Verification.json) records hashes and full-decode checks. This compact publication contains selected recordings, plots and case summaries; the original simulation histories and scenario banks remain in the local results archive.
