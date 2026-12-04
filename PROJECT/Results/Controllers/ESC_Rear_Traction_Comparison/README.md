# Temporary ESC rear-traction comparison

**Publication status: temporary, pending review.**

[Watch the synchronized 2D comparison](https://horacio135.github.io/Vehicle-Control-Systems/#esc-traction) · [MP4](ESC_rear_traction_100_50_25_2D_x4.mp4) · [Metrics](Metrics.csv)

Three original-Q, 14-corner complete-loop runs compare the fraction of positive traction retained on the opposite, unbraked rear wheel while ESC brakes a rear wheel: **100%, 50%, and 25%**. ESC-braked wheels receive no motor demand. Front-only ESC braking leaves both rear drive demands unchanged. The reduction acts after TC and before the final ABS operation; it scales requested force, not guaranteed transmitted tyre force.

All cases include noisy sensors, state estimation, ABS, TC and ESC, with the same track, planner, controller gains and random seed 1. The test Q is `diag([0.02 0.02 0.005 0.10 0.10].^2)`: the original P5 values extended to lateral velocity. It does not replace the selected global Q configuration. The mixed-demand plant retains the historical braking law on braked wheels and the existing longitudinal Pacejka law on driven rear wheels, with one common vehicle integration.

| Retained opposite-rear traction | Lap [s] | Maximum speed [m/s] | Maximum path error [m] | CG outside corridor [%] |

|---|---:|---:|---:|---:|

| 100% | 61.278 | 25.192 | 5.022 | 3.747 |

| 50% | 92.910 | 18.972 | 1.248 | 0 |

| 25% | 99.100 | 14.431 | 1.378 | 0 |

The 50% case offers the better time/path-error tradeoff in this single-seed comparison. Reducing opposite-rear traction reduces the longitudinal force imbalance that contributes to yaw, but these runs also change speed and operating conditions. Maximum yaw acceleration falls, while its RMS does not improve. ESC remains active for about 96% of both reduced-traction runs. The change is not a validated solution to abrupt intervention; no additional ramp was introduced.

**A completed lap is not a clean-course guarantee.** The 100% case leaves the corridor. Zero CG departures in the reduced cases does not verify body clearance or absence of cone contacts. These are diagnostic simulation results, not experimental validation or a definitive configuration.

The video runs at **4×**, synchronized by simulation time, with an overview and three close views. Blue: 100%; orange: 50%; green: 25%. Dotted contours show estimated poses. Once a case finishes, its final pose and telemetry are held and explicitly labelled finished while the other cases continue. Duration: 24.85 s; 20 fps. Existing Spanish recorded labels are retained.

![Trajectory, speed and path-error comparison](Comparison.png)
