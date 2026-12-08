# Current State — portable FS_Horacio core

[Project map](../README.md) · [Controllers](../Development/Controllers/README.md#section-1) · [Selected V3 verification](../Results/Complete%20Loop/Selection_V3_2026_12_08/README.md)

Selected on **8 December 2026**: **ESC V3 with speed-dependent activation and motor cut during selective braking**, Q = diag([0.02 0.02 0.0001 0.01 0.01].^2), R = diag([0.85 0.85].^2). This promotes the latest successful V3 complete-loop calibration to the portable core; it does not change tyre equations, sensor noise, the estimator algorithm, nominal tracking, ABS or TC. The selected reference is not experimental identification or a robustness guarantee. The former 14-corner calibration remains a historical record, not the current default.

## Published scope

This directory contains **one project-authored Live Script and ten MATLAB block files**. Results, the 14-corner scenario Live Script, local LEEME and JSON files are deliberately excluded. The local scenario and its video are not uploaded or embedded elsewhere by this update.

**FS_Horacio.mlx is the vehicle core, not a standalone circuit demonstration.** Prepare an `escenario` structure in the calling workspace, then run it once. Opening and running the core without that input intentionally reports a missing-scenario error. In the complete local package, Circuito_14_curvas.mlx performs this preparation, the one core call and the 2D rendering.

```matlab

% pista and perfil are prepared by your own scenario.

escenario = struct('pista',pista,'perfil',perfil);

escenario.cfg = struct('obstaculo',[]);

escenario.opciones = struct('semilla',1,'ABS',true,'TC',true,'ESC',true, ...

    'usarSensoresEstimador',true,'salida',fullfile(pwd,'run_output'));

run(fullfile('PROJECT','Current State','FS_Horacio.mlx'));

% Outputs in the caller: resumen and archivo (saved history path).

```

This is an interface example, not a complete scenario generator. No manual execution of individual block files is needed.

## Scenario contract

| Input | Meaning |

|---|---|

| `escenario.pista` | Closed route with `centro` (N×2), `tangente` (N×2), `s`, `segmentoA`, `segmentoD`, `segmentoL` and `longitud`. Positions/lengths in metres; valid nonzero segments. Additional fields are preserved in saved data. |

| `escenario.perfil` | Periodic speed profile: `s`, `v` in m/s and `longitud`, consistent with the route. |

| `escenario.cfg` | Optional scenario overrides, including `obstaculo=[]` or a static obstacle with `X,Y`, and corridor/termination settings. |

| `escenario.plan` | Optional planner metadata saved alongside results; planning is performed by the external scenario. |

| `escenario.opciones` | Required options structure; may be empty. Supports seed, ABS/TC/ESC switches, sensor/estimator bypass, output directory, time limit and optional Q/R sigma overrides. |

The loop starts at the route's first point and tangent, from rest. It saves history and summary under `Resultados` by default, or under the supplied output directory. It does not create the route or render a video. The current projection and speed lookup assume a closed periodic route; arbitrary open-route operation is not claimed.

## Blocks and ownership

```mermaid

flowchart LR

  S["sensores.m"] -->|med| E["estimador.m"]

  E -->|est| C["controlador.m"]

  C -->|"four forces + steering"| D["modeloDinamico.m"]

  D -->|"next state + telemetry"| S

  R["External scenario: route and references"] --> C

```

| File | Responsibility |

|---|---|

| `FS_Horacio.mlx` | Vehicle configuration, initialization, time loop, generic route projection and result recording; helper functions are local to the Live Script. |

| `sensores.m` | GPS, planar IMU and steering measurements with the existing noise model. |

| `estimador.m` | Seven-state estimator, IMU propagation and measurement correction; local Kalman helper. |

| `controlador.m` | Capacity prediction, interface adaptation, nominal-control calls, motor cut during any selective ESC brake application/release, and one final ABS call per step. |

| `controlLongitudinal.m` | Existing aggressive driver/velocity-control logic and its local helpers. |

| `controlLateral.m` | Existing speed-dependent Pure Pursuit and local target search. |

| `controlTC.m` | Existing force-based rear-traction limitation. |

| `controlABS.m` | Existing stateful release/hold/reapply modulation of braking demands. |

| `controlESC.m` | Selected steering-priority ESC V3, speed-dependent entry/release thresholds, local predictor and selective-braking demand. |

| `emergencia.m` | Existing latched TTC emergency-braking demand; no new evasive-steering law. |

| `modeloDinamico.m` | 24-state plant, traction-only Pacejka, historical braking and Ackermann; all physical helpers are local. |

The five functional blocks are sensing, estimation, control, emergency and dynamics. Emergency is called as a subblock of the controller. External-file depth inside the core is **FS_Horacio → major block → control subblock**. An external scenario adds an outer caller; local helper calls do not add file dependencies.

ESC and emergency request actions; neither calls ABS directly. The coordinator combines demands and applies ABS once to final braking requests. During emergency, its demand takes priority, TC/ESC are bypassed and the final ABS remains governed by its enable switch. Without an obstacle, emergency stays inactive. Controller-owned capacity/memories are predicted from estimates and known commands, not read from hidden true tyre states.

```matlab

[z_next,tele] = modeloDinamico(z,u,p,dt);

u = [Fx_DI;Fx_DD;Fx_TI;Fx_TD;delta]; % N, rad

```

Each block carries explicit memory between calls; there are no global state variables. Wheel order is front-left, front-right, rear-left, rear-right. Steering is the equivalent road-wheel angle, not steering-wheel rotation.

## Selected configuration and verification

Q and R are defined in the configuration section/local helpers of FS_Horacio:

```matlab

p.Q = diag([.02 .02 .0001 .01 .01].^2);

p.R = diag([.85 .85].^2);

```

Q corresponds to [X Y psi vx vy] process uncertainty; R is the GPS measurement covariance. The listed vectors are squared. Actual GPS noise remains 0.5 m per axis; R changes the estimator assumption, not the generated noise. The selected verification uses seed 1, dt=0.002 s, ABS/TC/ESC on and a ±3° ESC correction limit. The excluded local 14-corner scenario retains the 35 m/s speed cap and 11/6/12 m/s² lateral/acceleration/braking planning bounds.

**Historical portable-refactor check, before this V3 selection:** the old 14-corner calibration completed in **47.168 s**. All **30 history fields** were exactly equal (`isequaln`, maximum difference zero) to the preceding portable run; that run had already matched all 29 original reference fields exactly. Emergency coordination separately matched the former coordinator for 150 synthetic steps, including ABS and latch persistence; this is a software regression, not a new stopping-distance validation.

Validation used MATLAB R2026a. The core and ten blocks require MATLAB only; the excluded local renderer additionally needs an available MPEG-4 VideoWriter profile. Copy this directory together and supply a compatible scenario. Do not recursively add historical versions to the MATLAB path.

Historical scenario reproduction uses the pinned [pre-portable implementation](https://github.com/Horacio135/Vehicle-Control-Systems/tree/56c1c752950ceb414cd42f2c798f8dbec8c28c5f/PROJECT/Current%20State) through [Tools](../Tools/README.md). Historical results and gallery recordings retain their original code/configuration; the new local render is not silently substituted for them.

The new defaults complete the latest-plant 33-corner check in **201.742 s**, with **3.810 m** maximum CG path error and **0.536%** of samples outside the corridor. Completion is not full containment; the selected parameters were not retuned after this observation. [Summary and limitations](../Results/Complete%20Loop/Selection_V3_2026_12_08/README.md).

## ESC selection and historical reproduction

V3 retains steering-first intervention and the ±3-degree correction limit. Its entry thresholds are 0.15 rad/s yaw-rate error or 5 degrees sideslip-reference error up to 30 km/h. A continuous parabolic factor reduces them to 0.015 rad/s and 0.5 degrees at 120 km/h; release thresholds scale with the same factor. Selective braking still requires an active ESC, no viable steering candidate and residual requested yaw moment above 30 N·m. Positive motor demand is cut whenever an ESC brake remains applied, including release; steering-only intervention does not by itself cut traction.

[The 6 December matched comparison](../Results/Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md) supplied the chosen Q/R and V3 activation policy. Its 198.912 s / 1.494 m result retains its recorded plant version. [The 8 December selection check](../Results/Complete%20Loop/Selection_V3_2026_12_08/README.md) separately checks the newly assembled defaults with the latest physical model; no old video is relabelled as a new run.

The preceding portable package remains accessible at [the pre-selection Git revision](https://github.com/Horacio135/Vehicle-Control-Systems/tree/4be71dceff196cda5599d51289e47b6e5c0743a3/PROJECT/Current%20State). Local copies are archived before synchronization. `runESC33Trial` pins the historical fixed-threshold ESC and selective-traction coordinator for its `selective` and `motor_cut` cases, so promoting Current State does not silently change those alternatives. Complete Git history is required for those historical cases. The earlier tractor-support V2 is not selected.

## Final academic acceptance

[Final 14-corner full-loop validation](../Results/Complete%20Loop/Final_14_2026_12_08/README.md): 47.530 s, maximum CG error 0.489 m, no CG samples outside the corridor, estimation position RMSE 0.197 m. Sensors, estimator, ABS, TC and ESC V3 are active with the selected defaults and seed 1. This closes the academic project, with the documented scope limitations.
