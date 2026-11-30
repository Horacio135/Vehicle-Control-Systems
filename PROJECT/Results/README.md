# Results

[Project map](../README.md) · [Selected run](Complete%20Loop/Selected_14_2026_11_30/README.md) · [Video gallery](https://horacio135.github.io/Vehicle-Control-Systems/)

Results are grouped by the area they validate. They contain recorded evidence and metadata; source development belongs to the corresponding project area and tools.

| Group | Contents |
|---|---|
| [Dynamics](Dynamics/README.md) | Adhesion circle, load transfer, slip, braking and Ackermann evidence |
| [Controllers](Controllers/README.md) | ABS, TC/ESC manoeuvres, traction coordination and emergency regression |
| [Complete Loop](Complete%20Loop/README.md) | Full-loop campaigns, modular integration and selected latest reference |
| [Auxiliary](Auxiliary/README.md) | Sensing, estimation and Q/R studies |
| [Historical](Historical/README.md) | Earlier tracking, speed-map and 3D campaigns |
| [Numerical](Numerical/README.md) | Fifty historical run records and deduplicated sampled telemetry |

The selected 14-corner loop completes in **47.168 s**, with **0.360 m** maximum actual path error, **0.118 m** position-estimator RMSE and **0% CG-outside time**. The earlier 33-corner estimated loop remains **191.074 s**; it uses its original selective-braking ESC and covariance configuration.

No older run has been reassigned to the selected state. Completion is not full-body cone clearance, robust performance across all seeds or experimental validation of a real vehicle. Experimental ESC V2 has block checks only and no lap/video result.
