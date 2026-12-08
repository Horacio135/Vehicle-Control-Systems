# Final integrated validation — 14 corners

[Watch the final recording](https://horacio135.github.io/Vehicle-Control-Systems/#final-validation) · [Final executable](../../../Current%20State/README.md) · [Submission documents](../../Final_Delivery/README.md)

Final academic acceptance run, 8 December 2026. The published Current State and the simulated package have identical SHA-256 hashes for all eleven runtime files; see [Source_Hashes.json](Source_Hashes.json). No controller, physical equation, sensor noise or covariance was retuned for this recording.

| Setting | Value |
|---|---|
| Loop | Sensors, seven-state estimator, ABS, TC and speed-dependent ESC V3 |
| Q | diag([0.02 0.02 0.0001 0.01 0.01].^2) |
| R | diag([0.85 0.85].^2) |
| Actual GPS standard deviation | 0.5 m per axis |
| Seed / integration step | 1 / 0.002 s |
| Speed-reference cap | 35 m/s |
| Planner lateral / accelerating / braking bounds | 11 / 6 / 12 m/s² |

| Recorded result | Value |
|---|---|
| Completed lap | 47.530 s |
| Maximum lateral CG error | 0.488935 m |
| CG samples outside the corridor | 0% |
| Position-estimation RMSE | 0.197175 m |
| ABS / TC limiting time | 9.552 / 23.214 s |
| ESC active time | 14.526 s |
| ESC steering / selective braking | 12.936 / 4.428 s |
| Maximum ESC steering correction | 2.955580 degrees |
| Emergency / projected loads | 0 s / 0 samples |

The blue body is actual motion; the orange dotted outline is the estimated pose. The video plays at normal simulation speed. Controller indicators overlap and must not be added as exclusive time categories. The MP4 duration includes frame sampling and can differ slightly from the numerical lap time.

This closes the stated academic implementation and integrated-evaluation scope. It establishes a completed lap with CG containment for this configuration and seed, not experimental tyre identification, multiseed robustness, full-body cone clearance or guaranteed stability. The separate latest-plant 33-corner run retains its recorded 0.536% CG excursions; this final test does not erase that limitation.

Files: [video](Final_14_Complete_Loop_2D_x1.mp4), [metrics](Summary.json), [complete history with geometry and parameters](History.mat), [trajectory and estimation figure](Trajectory_and_Estimation.png). The local scenario Live Script remains excluded as previously requested. The saved history allows audit/replay without the confidential teaching documents; the public core still expects a caller-supplied scenario.
