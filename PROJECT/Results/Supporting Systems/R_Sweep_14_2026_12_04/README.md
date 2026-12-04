# Temporary 14-corner R comparison

**Publication status: temporary, pending review.** This recording does not replace the selected current configuration.

[Watch the comparison](https://horacio135.github.io/Vehicle-Control-Systems/#r-sweep-14-temporary) · [MP4](Comparison_2D_x1.mp4) · [Metrics](Metrics.json)

Five saved runs of the portable `FS_Horacio` loop compare equal GPS covariance standard-deviation settings of 0.75, 0.80, 0.85, 0.90 and 0.95 m. Each uses `R = diag([sigma_R sigma_R].^2)` and original `Q = diag([0.02 0.02 0.005 0.10 0.10].^2)`. Sensor noise is unchanged (GPS sigma 0.5 m); all runs use seed 1, sensors, estimation, ABS, TC and steering-priority ESC. The 14-corner speed profile is capped at 35 m/s.

| sigma R before square | R diagonal | Lap time (s) | Maximum lateral CG error (m) |
|---|---|---|---|
| 0.75 | 0.5625 | 56.312 | 2.597 |
| 0.80 | 0.6400 | 56.432 | 6.036 |
| 0.85 | 0.7225 | 53.002 | 1.083 |
| 0.90 | 0.8100 | 55.984 | 6.333 |
| 0.95 | 0.9025 | 53.530 | 5.105 |

All five satisfy the native lap-completion criterion. Completion does not imply continuous lane containment or full-body cone clearance. These are single-seed comparisons, not a robustness study.

The normal-speed video uses one shared simulation clock, a circuit overview and five equally scaled close views. A finished vehicle stays at its last recorded pose, labelled with its completion time. It displays actual vehicle poses; no estimated outlines are drawn. MATLAB VideoWriter renders existing saved histories without rerunning the simulations or changing the model. The [verification record](Video_Verification.json) records dimensions, timing and covariance settings. Original Spanish video labels are retained.
