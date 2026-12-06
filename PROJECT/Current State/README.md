# Current State — portable FS_Horacio core

[Project map](../README.md) · [Controllers](../Development/Controllers/README.md#section-1) · [Selected numerical evidence](../Results/Complete%20Loop/Selected_14_2026_11_30/README.md)

Updated 3 December 2026 from the local **VersionFinal_V1** package. This is the current portable implementation of the validated system. It reorganizes code and integrates the existing emergency demand into the coordinator; it does not retune the plant, sensor noise, estimator or normal-control laws. It is not a frozen final release or experimental vehicle validation.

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

| `controlador.m` | Capacity prediction, interface adaptation, nominal-control calls, demand arbitration and one final ABS call per step. |

| `controlLongitudinal.m` | Existing aggressive driver/velocity-control logic and its local helpers. |

| `controlLateral.m` | Existing speed-dependent Pure Pursuit and local target search. |

| `controlTC.m` | Existing force-based rear-traction limitation. |

| `controlABS.m` | Existing stateful release/hold/reapply modulation of braking demands. |

| `controlESC.m` | Steering-priority ESC V1, local predictor and selective-braking demand. |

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

p.Q = diag([.001 .001 .00001 .003 .003].^2);

p.R = diag([1 1].^2);

```

Actual GPS noise remains 0.5 m per axis. The reference uses seed 1, dt=0.002 s, ABS/TC/ESC on and a ±3° ESC correction limit. The excluded local 14-corner scenario retains the 35 m/s speed cap and 11/6/12 m/s² lateral/acceleration/braking planning bounds.

The portable scenario completed in **47.168 s**. All **30 history fields** were exactly equal (`isequaln`, maximum difference zero) to the preceding portable run; that run had already matched all 29 original reference fields exactly. Emergency coordination separately matched the former coordinator for 150 synthetic steps, including ABS and latch persistence; this is a software regression, not a new stopping-distance validation.

Validation used MATLAB R2026a. The core and ten blocks require MATLAB only; the excluded local renderer additionally needs an available MPEG-4 VideoWriter profile. Copy this directory together and supply a compatible scenario. Do not recursively add historical versions to the MATLAB path.

Historical scenario reproduction uses the pinned [pre-portable implementation](https://github.com/Horacio135/Vehicle-Control-Systems/tree/56c1c752950ceb414cd42f2c798f8dbec8c28c5f/PROJECT/Current%20State) through [Tools](../Tools/README.md). Historical results and gallery recordings retain their original code/configuration; the new local render is not silently substituted for them.

## Experimental work after the selected reference

The 6 December [ESC V3](../Development/Controllers/ESC/README.md#esc-v3-speed-dependent-activation-6-december) and motor-cut coordinator remain experimental sources outside this folder. They do not replace this selected portable package. The [matched 33-corner campaign](../Results/Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md) uses Q `[.02 .02 .0001 .01 .01]` and R `[.85 .85]` before squaring, not this folder's selected 14-corner calibration. Use `runESC33Trial` to assemble either experimental variant without editing this core.
