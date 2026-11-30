# Dynamic-model development

[Project map](../README.md) · [Physical theory and decisions](Theory.md) · [Selected implementation](../Current%20State/Dinamica/pasoDinamicoSoloTraccion.m) · [Physical results](../Results/Dynamics/README.md)

This area records the project's main physical-model development. The current runnable plant is canonical in Current State; historical sources here explain the progression without duplicating active blocks.

| Stage | Development |
|---|---|
| V1–V2 | Four-contact planar motion and wheel-by-wheel telemetry |
| V3–V4 | Shared adhesion circle, load transfer and load-dependent stiffness |
| V5–V6 | Loss/recovery approximations and wheel-coordinate force calculations |
| V7–V8 | Modular manoeuvres, braking lock/recovery and the z,u,p,dt interface |
| Later | Traction-only Pacejka with rear wheel rotation, restored historical braking, Ackermann geometry and mixed per-wheel demands |

[Source Exports](Source%20Exports/README.md) contains the V1–V8 addition files and reconstruction recipes. [Standalone V8](History/Standalone_V8/README.md) preserves the first unique callable plant and plant-only template. [Archived physical alternatives](Archived%20Models/README.md) are review references; byte-identical helpers are shared with the canonical source instead of copied.

The V9–V12 tracking, planning and visualization work now belongs to [minor improvements](../minor%20improvements/README.md); its chronology remains in [Versions](../Documentation/Versions/README.md). ABS/TC/ESC laws are described in [Controller Development](../Controller%20Development/README.md).

No equations were retuned during this reorganization. The selected mixed-demand plant is the already-tested local source used in the 30 November covariance runs. These are model-development and simulation results, not identified real-tyre parameters.
