# Same-seed Q/R comparison — 30 November

[Results](../../README.md) · [Selected reference](../../Complete%20Loop/Selected_14_2026_11_30/README.md)

All six runs use the same 14-corner circuit, driver, steering ESC V1 ±3°, ABS, TC, seed 1 and actual sensor noise. Values shown are the vectors before squaring, ordered X Y ψ vx vy for Q and GPS X Y for R. R changes measurement confidence, not simulated noise.

| Case | Q vector before square | R vector before square | Lap [s] | Max path error [m] | Position RMSE [m] | CG outside [%] |
|---|---|---|---:|---:|---:|---:|
| [originalQ_R07](../../Auxiliary/Covariance_2026_11_30/originalQ_R07/Simulation_2D_x1.mp4) | [0.02, 0.02, 0.005, 0.1, 0.1] | [0.7, 0.7] | 56.456 | 1.610 | 0.339 | 0.949 |
| [xy003_R07](../../Auxiliary/Covariance_2026_11_30/xy003_R07/Simulation_2D_x1.mp4) | [0.003, 0.003, 0.005, 0.1, 0.1] | [0.7, 0.7] | 53.554 | 1.031 | 0.330 | 0.000 |
| [originalQ_R1](../../Auxiliary/Covariance_2026_11_30/originalQ_R1/Simulation_2D_x1.mp4) | [0.02, 0.02, 0.005, 0.1, 0.1] | [1.0, 1.0] | 51.646 | 0.716 | 0.304 | 0.000 |
| [xy003_R1](../../Auxiliary/Covariance_2026_11_30/xy003_R1/Simulation_2D_x1.mp4) | [0.003, 0.003, 0.005, 0.1, 0.1] | [1.0, 1.0] | 50.448 | 1.722 | 0.300 | 0.880 |
| [reducedQ_R07](../../Auxiliary/Covariance_2026_11_30/reducedQ_R07/Simulation_2D_x1.mp4) | [0.001, 0.001, 1e-05, 0.003, 0.003] | [0.7, 0.7] | 47.202 | 0.374 | 0.127 | 0.000 |
| [reducedQ_R1](../../Complete%20Loop/Selected_14_2026_11_30/Simulation_2D_x1.mp4) | [0.001, 0.001, 1e-05, 0.003, 0.003] | [1.0, 1.0] | 47.168 | 0.360 | 0.118 | 0.000 |

The selected reduced-Q/R=1 case is stored once under Complete Loop. Other rows link to their recorded video and retain History.mat, Preview.png and Summary.json in their case directory. The .003 cases change only the first two Q terms; the historical reduced Q also changes its remaining terms. Faster completion alone does not establish better tracking. Case specifications live under minor improvements/Simulation/Scenarios and share Current State/simularCircuito14.m.
