# Selected 14-corner complete loop

[Current State](../../../Current%20State/README.md) · [All results](../../README.md) · [Covariance comparison](../../Supporting%20Systems/Covariance_2026_11_30/README.md#section-1)

Selected on 30 November 2026: steering-priority ESC V1 ±3°, modulated ABS, TC, sensors and the seven-state estimator. Q vector before squaring [0.001 0.001 0.00001 0.003 0.003]; R vector before squaring [1 1]; seed 1; simulated GPS noise 0.5 m. The actual sensor-noise setting was not reduced.

| Metric | Recorded value |

|---|---:|

| Lap time | 47.168 s |

| Maximum actual lateral path error | 0.360 m |

| Position-estimation RMSE | 0.118 m |

| CG outside corridor | 0% |

| ESC steering / net braking time | 3.110 / 0.704 s |

[Normal-speed 2D video](Simulation_2D_x1.mp4), [full history](History.mat), [summary](Summary.json) and [runtime verification](Runtime_Verification.json) are retained. The orange dotted outline is the estimated pose. The reproduction check after reorganization matches 47.168 s; the direct-state reference matches 47.112 s.

This is one noise realization and a CG corridor check, not a full-body clearance or robustness guarantee. This configuration is selected, not formally frozen as the final project release.
