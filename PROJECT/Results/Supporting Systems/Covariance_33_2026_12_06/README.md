# 33-corner covariance and ESC coordination studies, 4–6 December

[Results index](../README.md) · [V3 matched comparison](../../Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md)

These records preserve the unsuccessful tuning attempts as well as successful runs. All use seed 1, the 33-corner route, a 40 m/s reference cap, sensors/EKF and ABS/TC/ESC. Unless identified as `motorcut`, they use the steering-priority selective-traction coordinator. Native completion stops at one lap; actual lateral error over 10 m terminates a run. Completion is distinct from remaining within the ±3 m CG corridor.

Every listed Q/R vector is **before squaring**. `Q=diag(q.^2)` represents process uncertainty for `[X Y psi vx vy]`; `R=diag(r.^2)` represents GPS measurement covariance. GPS noise generation remains 0.5 m per axis. The gyro measurement is not directly filtered by changing GPS R. Lower process covariance may smooth corrections but does not guarantee a better closed-loop trajectory.

| Campaign / metric record | Specification | Outcome |
|---|---|---|
| [R_originalQ](R_originalQ__Metrics.csv) | Q `[.02 .02 .005 .1 .1]`; R `.50:.05:1` on both axes | No completions; largest progress 58.57% at R sigma .90 |
| [Q_XY_R090](Q_XY_R090__Metrics.csv) | Q position `.015,.010,.005,.003`; other Q terms original; R sigma .90 | No completions |
| [Q_XY_R096_R100](Q_XY_R096_R100__Metrics.csv) | Q position `.001,.002,.003`; R sigma .96 or 1; other Q terms original | No completions |
| [Q_psi_XY008_V010](Q_psi_XY008_V010__Metrics.csv) | Q `[.08 .08 psi .1 .1]`; five psi values; R sigma .85 | No completions; best progress 10.84% |
| [Q_psi_XY008_V001](Q_psi_XY008_V001__Metrics.csv) | Q `[.08 .08 psi .01 .01]`; same psi sweep | No completions; progress near 5% |
| [Q_psi_XY002_selective](Q_psi_XY002_selective__Metrics.csv) | Corrected Q `[.02 .02 psi .01 .01]`; selective traction | No completions; best progress 58.04% at psi .00005 |
| [Q_psi_XY002_motorcut](Q_psi_XY002_motorcut__Metrics.csv) | Corrected Q; no positive motor demand during any selective ESC braking | Three completions; psi .00001 completes in 190.532 s with 1.084 m maximum CG error and no CG departures |

The five yaw-process sigma values are `.001, .0005, .0001, .00005, .00001`. The `.08` position value was an input mistake, later explicitly corrected to `.02`. Those earlier runs remain useful diagnostics, but must not be presented as tuning the corrected original position settings. Changing only X/Y does not reproduce the fully reduced earlier Q `[.001 .001 .00001 .003 .003]`.

For corrected Q with motor cut, psi .0001 and .00005 complete in 207.552 and 206.210 s but have approximately 6 m maximum CG errors and corridor excursions. The .00001 result is a separate, better-contained candidate, not the Q used in the matched V3 comparison. The latter deliberately holds psi at .0001 to isolate the supervisory threshold change.

Nonmonotonic progress in a noisy closed loop does not establish a universal Q/R ordering. Different control actions produce different physical trajectories and hence different readings even with a common noise seed. Future robustness checks must use multiple seeds and manoeuvres; none are claimed here.

Files use flat campaign prefixes. Each has CSV/JSON metrics and a configuration JSON. Available PNGs retain the actual trajectories. Intermediate full histories/videos remain in the local campaign archive; the fixed/V3 pair's full histories and videos are published with its result page to support detailed comparison. No source package is duplicated here.

Reproduce a numerical case with `runESC33Trial('selective',q,r,outputDirectory,1)` or `runESC33Trial('motor_cut',q,r,outputDirectory,1)` from [Tools](../../../Tools/README.md). The helper leaves dynamics and sensor/estimator internals unchanged.
