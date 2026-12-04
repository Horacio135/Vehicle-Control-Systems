# Steering-priority ESC V1 with original Q

**Official gallery recording. Its original run configuration is retained; this does not replace the selected current reference.**

[Watch in the gallery](https://horacio135.github.io/Vehicle-Control-Systems/#esc-steering) · [MP4](ESC_steering_V1_3deg_original_Q_14corners_2D_x1.mp4) · [Metrics](Metrics.csv)

This is the saved 14-corner full-loop run with steering correction limited to **±3 degrees, noise seed 1**, noisy sensors, the existing EKF, ABS and TC. Q remains `diag([0.02 0.02 0.005 0.10 0.10].^2)` throughout these trials. The sensor/estimator block algorithms, noise settings, R and P0 were not changed. No new sensor errors were added. Filtering and the reference/error calculations described below are internal to this experimental ESC.

Pure Pursuit supplies nominal steering. Every 10 ms a saturated bicycle predictor evaluates a finite set of steering corrections over 0.30 s. A candidate passing the predictor checks takes priority; when none passes, selective braking supports the best candidate using the estimated remaining yaw moment. A steady-state sideslip reference, steering correction ramp and controller-local filtering are used. This is a finite-candidate supervisor, not a full MPC optimizer or a proof that every unsafe state can be recovered. Its parameters are initial project assumptions, not identified production calibrations.

The plant is unchanged relative to the preceding mixed traction/braking tests. TC and the modulated ABS are retained. When ESC brakes a rear wheel, the opposite rear wheel retains the previous 50% drive-demand setting. The preceding brake-only seed-1 reference takes 92.910 s, with 1.248 m maximum lateral error and 89.580 s of ESC braking.

| Correction limit | Noise seed | Lap [s] | Maximum path error [m] | CG outside corridor [%] |

|---|---:|---:|---:|---:|

| ±3° | 1 | 59.848 | 1.037 | 0 |

| ±3° | 2 | 60.760 | 0.980 | 0 |

| ±3° | 3 | 59.876 | 1.092 | 0 |

| ±6° | 1 | 56.794 | 2.436 | 2.715 |

The video is the first row, played at normal speed: 59.90 s, 20 fps. Blue is actual vehicle motion; the dotted orange outline is estimated pose. The lower plot shows nominal steering, final steering and the applied ESC correction. Wheel colour indicates requested traction/braking, not guaranteed transmitted force.

In the paired seed-1 comparison, lap time decreases by 35.6%; ESC braking decreases from 96.4% to 76.0% of lap time. This compares the complete new supervisor, including its filtering, reference and arbitration, rather than isolating steering as the only changed element. Intervention is still frequent. The three ±3° runs retain their centre of gravity inside the corridor, but body clearance and absence of cone contact have not been verified. The ±6° run leaves the corridor. These results do not establish comprehensive robustness or experimental validation.

**Zero-noise discussion was deductive only:** no additional zero-noise simulation was performed. Q is process-model covariance inside the estimator, not an injected-noise generator. Real transients and model/reference discrepancies could still activate ESC without sensor noise, but exact activation on a hypothetical changed lap cannot be inferred from this recording.

Research sources and decision rationale remain recorded locally for a later documentation update. Publishing this video does not replace any selected control/estimation configuration.

![Comparison including repeat noise seeds](Comparison.png)
