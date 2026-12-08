# Results

[Project map](../README.md) · [Development and decisions](../Development/README.md#section-1) · [Gallery](https://horacio135.github.io/Vehicle-Control-Systems/)

Each experiment keeps its original configuration, metrics, histories and media. Results explain the test and its conclusions, while the subsystem's development page owns the theory and design rationale.

| Area | Evidence |

|---|---|

| [Dynamics](Dynamics/README.md) | Adhesion, slip, load transfer, braking and Ackermann |

| [Controllers](Controllers/README.md) | ABS/TC/ESC comparisons and emergency checks |

| [Complete loop](Complete%20Loop/README.md) | Integrated vehicle, sensing/estimation and controller campaigns |

| [Supporting systems](Supporting%20Systems/README.md) | Sensors, estimator, mapping, tracking, demanding scenarios and visualization; historical and later runs together by function |

| [Shared data](Data/README.md) | Fifty experiment records with identical sampled data stored once |

The former selected 14-corner record retains 47.168 s, maximum actual path error 0.360 m and position-estimation RMSE 0.118 m as historical evidence. The 8 December selected reference is V3 with Q sigma [.02 .02 .0001 .01 .01] and R sigma [.85 .85]. The portable refactor preserved its history exactly. The excluded local portable scenario/video is not published by this reorganization. The older 33-corner record remains 191.074 s with its own implementation. Completion/CG containment is not full-body cone-clearance or physical validation.

**6 December development evidence:** [matched ESC V3 comparison](Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md) and [33-corner covariance studies](Supporting%20Systems/Covariance_33_2026_12_06/README.md). These are separate experimental configurations; the selected reference is unchanged.

**8 December selection check:** [ESC V3 and Q/R defaults with the latest plant](Complete%20Loop/Selection_V3_2026_12_08/README.md): 201.742 s, 3.810 m maximum CG error, 0.536% of samples outside the corridor. The user-selected configuration is retained; this is not a fully contained-lap validation.

## Final academic acceptance

[Final 14-corner full-loop validation](Complete%20Loop/Final_14_2026_12_08/README.md): 47.530 s, maximum CG error 0.489 m, no CG samples outside the corridor, estimation position RMSE 0.197 m. Sensors, estimator, ABS, TC and ESC V3 are active with the selected defaults and seed 1. This closes the academic project, with the documented scope limitations.

[Final delivery: report, editable LaTeX and defence presentation](Final_Delivery/README.md).
