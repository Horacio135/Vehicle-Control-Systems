# ESC motor-cut development trial — 33 corners

[Watch the 2D recording](https://horacio135.github.io/Vehicle-Control-Systems/#esc-motor-cut-33) · [MP4](ESC_motor_cut_33_corners_2D_x1.mp4) · [Comparison](Comparison.csv)

This experimental trial removes every positive motor-force request while any selective ESC brake remains applied, including its release tail. Driver braking and the final ABS operation remain active. Steering-only ESC correction does not trigger this motor cut. The selected current package is unchanged.

Both cases use `Q = diag([0.08 0.08 0.00005 0.01 0.01].^2)`, `R = diag([0.85 0.85].^2)`, seed 1, unchanged sensor-noise settings, sensors, EKF, ABS, TC and steering-priority ESC. The 33-corner circuit is 4,908.205 m long and 6 m wide, with a 40 m/s reference-speed cap.

| Policy | Time to termination | Circuit progress |
|---|---|---|
| Previous selective-traction policy | 12.050 s | 4.99% |
| No motor demand during any selective ESC braking | 209.128 s | 97.48% |

**Neither run completes the lap.** Both terminate when actual lateral error exceeds 10 m. The motor-cut policy greatly extends progress in this seed, but the remaining final departure is retained. Motor cut is active for 71.430 s; no sample combines positive motor-force demand with selective ESC braking. This condition concerns requested motor force, not an assertion that all instantaneous tyre forces must be negative.

The normal-speed video shows the actual blue car, its orange dotted estimated footprint, the corresponding trajectory tails and nominal/final steering with ESC correction. It replays the saved 209.128 s history at 20 fps. The published MP4 is compressed from the original MATLAB recording to meet GitHub's file-size limit, preserving 1600 × 950 resolution, all 4,184 frames and approximately 209.2 s playback. See [video verification](Video_Verification.json). No estimator, tyre model or control calibration was changed during rendering/publication.
