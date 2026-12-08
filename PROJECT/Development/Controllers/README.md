<a id="section-1"></a>

# Controller development

[Project map](../../README.md) · [Selected runtime](../../Current%20State/README.md) · [Controller results](../../Results/Controllers/README.md)

This directory explains the project's main control development. The selected executable blocks live once in Current State. Historical laws, test protocols and experimental variants are stored here only when they add unique implementation or design evidence.

| Area | Development and status |

|---|---|

| [ABS](ABS/README.md#section-1) | Force limiter, 0.98 activation margin and stateful release/hold/reapply modulation; selected |

| [TC](TC.md) | Positive rear-traction limitation with equal motor allocation; selected prior force-based law |

| [ESC](ESC/README.md#section-1) | Selective braking, traction coordination and steering-priority recovery; speed-dependent V3 selected, tractor-support V2 a closed, unselected experiment |

| [Emergency](Emergency/README.md) | Existing emergency demand routed through ABS; compact software regression |

| [Validation](Validation.md#section-1) | Recorded scenarios, restoration references and comparisons |

[Initial extraction](README.md#section-2) documents the earlier block interfaces. Obsolete complete Blocks/Archive packages are recovered from the clean historical Git snapshot when needed; they are not alternative current packages.

The portable coordinator is now `Current State/controlador.m`: nominal control, TC, steering ESC, emergency arbitration and one shared final ABS application. Helpers are local to their owning block. See [portable architecture](../README.md#section-2).


## Current nominal control: longitudinal demand

[controlLongitudinal.m](../../Current%20State/controlLongitudinal.m) receives estimated body longitudinal speed `est.vx` and planned speed `ref.v_set`. It returns **one total longitudinal force request**, not four wheel forces. Its memory contains the previous smoothed force, a driver mode and the PI integral.

With `e=vRef-vx`, the selected aggressive-driver mode enters full acceleration for `e>0.35` m/s and full braking for `e<-0.35` m/s. Hysteresis returns an accelerating mode to speed maintenance when `e<=0.05`, or a braking mode when `e>=-0.05`. Full demands are +5000 N and −5000 N. This is the chosen test-driver behaviour, not a physical pedal or engine identification.

Near the reference, the maintenance PI computes

$$I_{k+1}=I_k+e_k dt,\qquad F^*=K_p e_k+K_i I_{k+1},$$

with selected gains Kp=800 N/(m/s) and Ki=200 N/m and saturation at the same driving/braking bounds. The integral is not accumulated during full-demand modes. The coordinator additionally restores its preceding value during positive nominal demand with active ESC; this does not undo the smoothed driver-force state.

The requested target is approached exponentially:

$$F_{k+1}=F_k+(1-e^{-dt/\tau})(F^*-F_k).$$

`tau=0.010` s when the target rises and `tau=0.020` s when it falls. **The function returns the stored force at the start of the step, then updates memory for the next call.** This one-sample timing is part of the validated implementation. The fast continuous demand exposes saturation and instability rather than concealing them with a cautious driver; subsequent TC/ESC/ABS arbitration still limits or replaces wheel requests.

## Current nominal control: lateral tracking

[controlLateral.m](../../Current%20State/controlLateral.m) receives estimated `X,Y,psi,vx`, route points and parameters. Its output is the equivalent front road-wheel angle. It does not itself regulate yaw stability or avoid obstacles.

The lookahead is a distance, not a number of cones:

$$L_d=L_{d0}+k_{Ld}\max(v_x,0),\qquad
\alpha=\mathrm{wrap}(\mathrm{atan2}(y_t-Y,x_t-X)-\psi),\qquad
\delta_{PP}=\mathrm{atan2}(2L\sin\alpha,L_d).$$

The selected `Ld0=1` m and `kLd=0.15` s give 1 m at rest and 6.25 m at 35 m/s. Each call finds the nearest sampled route point and searches forward around the periodic path for the first point whose Euclidean distance reaches `Ld`. It is a discrete target search, not an exact interpolated circle/path intersection. The fallback advances about N/10 samples if no sample reaches that distance. The final nominal angle is clipped to ±0.5 rad.

Longer lookahead smooths steering but can cut corners; shorter lookahead increases response and can worsen oscillation or steering demand. Neither setting guarantees cone clearance. Ackermann converts the central angle to individual front-wheel geometry in the plant; an inner wheel can turn more than the central-angle limit. ESC applies a separate correction to the nominal direction.

## Capacity prediction, signal ownership and arbitration

The core obtains the speed reference from the periodic profile at the **estimated** route position. Position/heading errors therefore affect both tracking and where a speed reduction is requested. The nominal controllers do not access the hidden tyre state.

`controlador.m` predicts loads and braking-capacity memories from estimated accelerations, nominal friction and the previous command. A load projection can scale the accelerations used for this capacity prediction when noise would otherwise imply negative loads. `est.zControl` is a 20-element compatibility vector, not a reconstruction of every true physical state: positions 9–12 are reserved ones, 13–16 are controller-owned braking factors and 17–20 are predicted lock flags. The [TC derivation](TC.md#calculation-implemented-in-the-code) and [ABS implementation](ABS/README.md#current-abs-implementation) explain their use.

The coordinator calls nominal lateral/longitudinal control, applies emergency priority if triggered, limits positive rear drive with TC, evaluates steering/selective braking with ESC, and applies ABS **once** to the resulting negative wheel requests. Memories stay explicit across steps. Requested force, post-controller command and transmitted contact force are different recorded quantities; slip, saturation and model timing can prevent equality. The sum of wheel forces also cannot describe the differential yaw moment by itself.

The complete 47.168 s reference is [integration evidence](../../Results/Complete%20Loop/Selected_14_2026_11_30/README.md), not an isolated proof that every nominal-control parameter is optimal. The [enabling improvements](../minor%20improvements/README.md) document speed planning, manoeuvre construction and historical calibration. The extraction interfaces below are a historical record, not another active coordinator.

---

<a id="section-2"></a>

## Historical callable-block extraction

[← Project](../../README.md) · [Plant-only simulation template](../Dynamics/Standalone_V8/README.md)

**This page describes the earlier extraction stage, not the active complete loop.** Use [Current State](../../Current%20State/README.md) for the seven-state EKF, Ackermann hybrid plant, connected force-based ABS/TC and external adapters. [Current evidence](../../Results/Complete%20Loop/Closed_Loop/README.md#section-1) includes the successful estimated loop and the retained failed attempt.

The historical stage exposed callable blocks alongside its unchanged plant and initializer. Longitudinal/lateral control came from V12; sensing, the four-state EKF and TTC emergency logic came from practice 5. Its original contracts and limitations are retained below. Statements that integration or ABS were pending refer to this extraction stage. This historical extraction has no ESC yaw law; the current package has a separately documented ESC implementation.

### Inputs and outputs

| MATLAB file | Call | Main output |

|---|---|---|

| [controlEmergencia.m](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Blocks/controlEmergencia.m) | `[FxE,deltaE,active,memE]=controlEmergencia(est,obst,delta,p,memE)` | Emergency braking demand and steering to retain |

| [controlLateral.m](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Blocks/controlLateral.m) | `[delta,memA]=controlLateral(est,path,p,memA)` | Requested front-wheel angle [rad] |

| [controlLongitudinal.m](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Blocks/controlLongitudinal.m) | `[Fx,memL]=controlLongitudinal(est,ref,p,memL,dt)` | Requested total longitudinal force [N] |

| [controlTraccion.m](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Blocks/controlTraccion.m) | `[FxRear,info]=controlTraccion(FxRearRequested,z,p,dt)` | Corrected rear-wheel traction requests [N] |

| [estimadorEstado.m](../Sensing%20and%20Estimation/estimador_original.m) | `[est,memK]=estimadorEstado(med,uPrevious,p,memK,dt)` | P5 estimated state |

| [sensores.m](../Sensing%20and%20Estimation/sensores_originales.m) | `med=sensores(z,tele,p,k)` | Noisy GPS/IMU measurements |

| [pasoDinamico.m](../Dynamics/Standalone_V8/pasoDinamico.m) | `[zNext,tele]=pasoDinamico(z,u,p,dt)` | Complete next physical state and telemetry |

| [inicializarEstadoDinamico.m](../Dynamics/Standalone_V8/inicializarEstadoDinamico.m) | `z=inicializarEstadoDinamico(motionState)` | Complete 20-component state |

References, physical/controller settings and persistent memories are explicit arguments: estimated state alone cannot define a desired path, target speed or obstacle location. Keep separate memories for lateral control, longitudinal control, the EKF and emergency logic.

### Emergency semantics

The P5 law checks whether a static obstacle is ahead and uses range / forward speed as TTC. Activation is latched until the caller resets `memE`. When active, the force request is `-p.Fx_brake_max`. When inactive, the emergency force output is zero and must **not** overwrite nominal driving demand.

P5 contains no evasive steering law. This block therefore receives `delta` from nominal lateral control and returns the same angle as `deltaE`, preserving P5 behaviour instead of forcing straight steering or inventing an avoidance manoeuvre.

```matlab

[delta,memA] = controlLateral(est,path,p,memA);

[Fx,memL] = controlLongitudinal(est,ref,p,memL,dt);

[FxE,deltaE,active,memE] = controlEmergencia(est,obst,delta,p,memE);

if active

    u = [FxE;deltaE];

else

    u = [Fx;delta];

end

```

This illustrates command arbitration, not a complete sensing/estimation simulation loop. It does not invoke the new traction limiter; ESC and ABS remain absent.

### Rear traction-demand limiter

```matlab

% Rear order: [TI TD] = [rear left, rear right].

p.tc_factor = 0.98;  % Optional override; the function defaults to 0.98.

[FxRearCorrected,info] = controlTraccion([FxTI FxTD],z,p,dt);

```

The block recomputes the same wheel-load transfer as the plant using the previous physical accelerations in z. It then uses `Fmax_peak_w = p.muw.*Fzw` and `Fmax_w = eta_brake.*Fmax_peak_w`. For traction, braking-capacity recovery over the current dt matches the plant's full-release update. The prediction is not written back to z: the physical block still updates its memory exactly once.

For each positive rear request, the rule is:

```matlab

FxCorrected = min(FxRequested, p.tc_factor * FmaxAvailable);

```

Zero and negative requests pass unchanged. A request containing only braking/zero values bypasses capacity calculation; its inactive diagnostics contain NaN capacities. Mixed-sign inputs limit only the positive component. A row or column input keeps its orientation. `info` exposes rear loads, nominal/effective capacities, thresholds and limitation flags.

The factor can be increased above one to deliberately permit demand beyond the calculated capacity. That can expose the existing loss-of-adhesion behaviour, but does not prescribe a particular oversteer angle or guarantee a faster lap. Zero suppresses positive demand entirely.

**Capacity definition:** the requested rule uses the plant's **combined-force radius**, not `sqrt(Fmax^2-Fy^2)`. Therefore 0.98 does not reserve a separately calculated lateral-force budget or guarantee no combined saturation in a corner.

**Historical integration limits:** z is the complete physical state, so this first block is a model-based/ideal-information limiter. The P5 estimator alone does not supply all its required capacity information. The output is independently limited per rear wheel, but the frozen plant still accepts a total force with fixed allocation. The limiter is not automatically connected, and summing unequal corrected requests does not reproduce their individual limits after the plant redistributes that total.

[Traction-limiter checks](../../Results/Complete%20Loop/Modular_Integration/Initial__traction_control_checks.json) verify exact capacity agreement with the plant, transfer asymmetry, post-brake recovery, threshold behaviour and unchanged braking requests.

### Measurements and estimates

`sensores` reads X, Y and yaw rate from `z`, and longitudinal physical acceleration from `tele.ax`. It applies P5 Gaussian noise, gyro bias, intermittent GPS and configurable GPS outage. The signal packet includes `acc`, `gyro`, `hay_gps`, `gps_X`, `gps_Y` and timestamp `t`. It does not pass perfect tyre forces or lock flags to the controllers as fictitious measurements.

Unlike the original P5 helper, this sensor block **does not recalculate bicycle acceleration**. Its acceleration truth comes from the actual four-wheel plant. Supply the state and telemetry corresponding to the measurement sample. Scheduling/caching those signals in the future complete loop remains a separate integration step.

The unchanged P5 EKF estimates only `[X,Y,psi,vx]`. It sets `est.vy=0` and uses `est.r=med.gyro`; it neither estimates lateral velocity nor removes gyro bias. Its acceleration integration is a simplified longitudinal approximation during lateral motion. `uPrevious` is retained for interface compatibility, although this original IMU-driven predictor does not use it.

### Parameters and initialization

The existing plant-only `runSimulation.m` now exposes these settings as well as the original physical parameters, while continuing to execute only the plant scenario:

```matlab

p.dt = cfg.dt;

p.Kp_v = 800; p.Ki_v = 200;

p.Ld0 = 2; p.kLd = 0.3; p.delta_max = 0.5;

p.conductor.tauAcel = 0.010; p.conductor.tauFreno = 0.020;

p.conductor.errorActivar = 0.35; p.conductor.errorSoltar = 0.05;

p.gps_sigma = 0.5; p.acc_sigma = 0.2; p.gyro_sigma = 0.01;

p.gps_cada = 25; p.gps_corte = []; p.gyro_bias = 0;

p.Q = diag([0.02 0.02 0.005 0.10].^2);

p.R = diag([p.gps_sigma p.gps_sigma].^2);

p.ttc_umbral = 2.0;

```

The drive/brake force limits still come from the scenario's physical `p` settings. The V12 acceleration time constant does not silently change `p.Fx_drive_max` from the plant-template value to 5000 N; set that request limit explicitly when selecting an aggressive scenario.

```matlab

memA = struct('idx',1);

memL = struct('Fx',0,'modo',0,'e_int',0);

memE = struct('latched',false);

memK.xh = [X0;Y0;psi0;vx0];  % Initial estimate, not the 20-component plant state

memK.P = diag([1 1 0.2 1]);

ref.v_set = targetSpeed;

```

Set `path` as an Nx2 reference trajectory, `obst.X/Y` as the static obstacle position, and preserve every returned memory. GPS sampling uses `p.dt`; the estimator and plant must use the same integration step. Set the random seed outside the sensors for repeatable tests.

### Frozen plant and relocation

The dynamic function and initializer have been moved here from Modular Architecture, byte-for-byte. The existing simulation template now points here. The plant still accepts `[Fx_total;delta]` and fixed force allocations; independent wheel braking remains a future interface decision.

[Plant provenance](../../Tools/Provenance/Initial_Extraction/plant_provenance.json) · [Original extraction checks](../../Tools/Provenance/Initial_Extraction/extraction_checks.json) · [Block source provenance](../../Tools/Provenance/Initial_Extraction/blocks_provenance.json)

[MATLAB block checks](../../Results/Complete%20Loop/Modular_Integration/Initial__block_checks.json) confirm exact V12 longitudinal/lateral outputs, exact solved-P5 EKF outputs, P5 emergency latching with steering preserved, GPS outages, configured noise statistics and unchanged plant-only results after relocation.
