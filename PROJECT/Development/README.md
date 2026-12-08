<a id="section-1"></a>

# Development: decisions, implementation and evidence

[Project map](../README.md) · [Objectives](../../README.md#objectives-and-scope) · [Chronology](Chronology.md) · [Current State](../Current%20State/README.md)

Each subsystem explains its problem, alternatives, chosen decision, implementation and results in the same area. The chronology is an index, not a second copy of the technical derivations. Historical source is retained only when it adds unique implementation evidence; the active blocks live once in Current State.

| Area | Purpose and decision record | Implementation / evidence |

|---|---|---|

| [Dynamics](Dynamics/README.md#section-1) | Per-wheel contact, combined adhesion, load transfer, loss/recovery, traction Pacejka and Ackermann; [theory and rationale](Dynamics/README.md#section-2) | Historical additions and source recipes; [physical results](../Results/Dynamics/README.md) |

| [Controllers](Controllers/README.md#section-1) | ABS, TC, selective/steering ESC and emergency; each topic combines its sources, choices and limits | [Active blocks](../Current%20State/README.md); [controller results](../Results/Controllers/README.md) |

| [Sensing and estimation](Sensing%20and%20Estimation/README.md#section-1) | Measurement channels, estimator adaptation and Q/R choices | [Estimator reasoning](Sensing%20and%20Estimation/README.md#section-2); [recorded evidence](../Results/Supporting%20Systems/README.md) |

| [minor improvements](minor%20improvements/README.md) | Enabling work that makes the core project testable: speed mapping, tracking calibration, demanding scenarios and visualization | Historical tracking/planning sources and [supporting results](../Results/Supporting%20Systems/README.md) |

| [Integration](README.md#section-2) | Portable block ownership, emergency arbitration and preserved behaviour | Exact 47.168 s regression; [current scenario contract](../Current%20State/README.md) |

## Cross-system decisions after V12

The following ledger summarizes decisions spanning more than one subsystem. The linked subsystem pages own the detailed equations, research and implementation. Entries describe their historical stage; newer current settings are stated in Current State.

| Decision | Reason | Consequence and limit |

|---|---|---|

| Keep requested and transmitted forces separate | An arbitrarily large motor/brake request must not create unlimited contact force | Telemetry preserves both demand and transmission |

| Reject longitudinal multiplication by the old lateral eta as the final law | Persistent excess demand did not explain wheel-speed evolution or mechanical recovery | Retain the test, introduce rotational driving slip |

| Introduce longitudinal Magic Formula and wheel inertia | Force–slip peak/post-peak behaviour needs a slip variable and torque balance | Illustrative radius, inertia, power and coefficients still need identification |

| Discard the full combined Pacejka V2 configuration | The uncalibrated coupling/unchanged force controller combination failed the circuit | Does not establish that pure lateral Pacejka is unsuitable |

| Select rear-traction-only Pacejka with historical braking | Preserve the chosen driving response while restoring the requested braking model | A declared hybrid, without complete rotational continuity at branch switching |

| Apply Ackermann and correct double steering in historical braking alpha | Parallel front angles and duplicated coordinate rotation were inconsistent | Shared turning geometry; actual dynamic slip is still permitted |

| Add ay and equivalent steering to sensors | Lateral manoeuvres require more than longitudinal acceleration and GPS | No fictional sensors for forces, friction or internal tyre memories |

| Extend the P5 EKF while retaining prediction/correction structure | vy=0 and longitudinal-only position equations fail during drift | Seven-state filter; no new bias observer or kinematic no-slip constraint |

| Keep tyre-memory calculations inside a controller-owned model | A controller must not read hidden physical tyre states as measurements | Memories receive no direct measurement noise; uncertainty arrives through inputs/assumptions |

| Close the loop with external adapters | Existing block internals were to remain unchanged without prior review | Thirteen block functions preserved byte-for-byte at loop closure |

| Retune residual Q in configuration | Inherited residual uncertainty was inappropriate once IMU uncertainty was explicitly propagated | Manual provisional tuning; same-measurement replay measures its effect |

| Query the speed profile using estimated position | True position in planning would leave a hidden perfect-state path | Truth is confined to sensor synthesis, initialization and evaluation |

| Retain the failed run and uncontrolled excursions | A successful controlled lap alone hides important failure modes | Videos, histories and chronology show both successes and limitations |

## Limits of the evidence

The selected ABS and TC compare forces; they are not validated production slip controllers. Completion and CG containment are not full-body cone clearance or experimental tyre identification. The selected plant is deliberately hybrid. Rejected trials and failed runs retain their own settings and dates; they are not silently presented as the current implementation.

Software publication checks and historical inventories belong in [Tools/Provenance](../Tools/Provenance/README.md#section-1), outside the main technical narrative.

## Review points retained from the integration decisions

The original uncontrolled departure preceded large estimator divergence; later velocity clamping exposed a plant/estimator mismatch. A completed lap alone does not validate the estimator. Keep these questions separate from controller performance, and test additional seeds, outages and same-measurement replay before stronger claims. No-reverse assumptions, steering-actuator limits and concurrent drive/selective-brake actuation remain modelling/review considerations. In the final V3 coordinator, positive motor requests are removed while any ESC brake remains applied, including its release. Steering-only correction retains traction. The local-wheel/50% policy is historical.

---

<a id="section-2"></a>

## Portable architecture — 3 December 2026

Current State is now the flat VersionFinal_V1 vehicle core: FS_Horacio.mlx and ten block m files. Geometry, speed planning and animation for the 14-corner test belong to its external scenario, which is deliberately not uploaded. Local results, LEEME and JSON files are also excluded. The README documents the public input contract.

The first portable organization reproduced all 29 prior history fields exactly; the subsequent external-scenario separation reproduced all 30 fields (including emergency activation) exactly, with zero difference and the same 47.168 s lap. Controller/plant equations and calibration were preserved. Emergency is now routed through the common coordinator and final ABS; the no-obstacle lap leaves it inactive. Its 150-step synthetic regression matched the preceding emergency coordinator exactly, including latch persistence.

Core depth is FS → major block → subblock. Local helper functions are internal to their owning file; a caller scenario is outside this core depth. The coordinator, rather than ESC itself, calls ABS once after combining braking requests. The physical block keeps the z,u,p,dt → z_next,tele contract.

The previous runnable 14-corner package remains recoverable at commit `56c1c752950ceb414cd42f2c798f8dbec8c28c5f`. Reproduction tools pin that package instead of pretending the newly published core includes the excluded route. Existing gallery videos keep their recorded versions; no new video is published by this change.

The one native Live Script now allowed is project-authored FS_Horacio, imported byte-for-byte from VersionFinal_V1. Its digest and extracted text are checked by the source-publication policy. Teacher documents, disguised exercise prose and other native Live Scripts remain forbidden. This narrow exception does not restore any removed teaching document.
