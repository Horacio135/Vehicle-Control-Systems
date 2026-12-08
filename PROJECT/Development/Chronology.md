# Development chronology

[Development](README.md#section-1) · [Current State](../Current%20State/README.md) · [Results](../Results/README.md)

Versions identify historical stages, not alternative current packages. The detailed rationale lives with each subsystem; this chronology retains source and evidence links.

## V01 · Initial dynamic model

### Problem and decision

Compare kinematic and dynamic responses while retaining a planar chassis.

### Implementation

Per-contact forces, chassis transformations and yaw moments are calculated alongside aerodynamic and rolling resistance. Fx and Fy still have independent limits.

**Source:** [CuatroruedasV1_simulacion.m](Dynamics/Source%20Exports/CuatroruedasV1_simulacion.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

The retained code additions and separately published results are the evidence; native teaching documents are excluded. No independent V1 numerical campaign is available; no error measurements are invented.

### Interpretation and limitations

Independent force limits do not correctly share adhesion under combined demands. This motivates V3.

## V02 · Four-wheel telemetry

### Problem and decision

Observe each wheel's forces and relate them to the vehicle trajectory.

### Implementation

pasoDinamico returns telemetry as well as the state. Logging and circular-manoeuvre plots are expanded.

**Source:** [CuatroruedasV2_simulacion_4ruedas.m](Dynamics/Source%20Exports/CuatroruedasV2_simulacion_4ruedas.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

The MLX and readable code export are retained. The file configures an 18 m/s skidpad; this value must not be attributed to every historical figure.

### Interpretation and limitations

Longitudinal and lateral forces still need a shared capacity constraint. Wheel angular velocities are not calculated.

## V03 · Friction circle

### Problem and decision

Prevent Fx and Fy from independently consuming the entire same contact capacity.

### Implementation

A common factor limits resultant force. Telemetry shows adhesion utilization and saturation during turning.

**Source:** [CuatroruedasV3_simulacion_circulo_adherencia.m](Dynamics/Source%20Exports/CuatroruedasV3_simulacion_circulo_adherencia.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

Five figures are retained: skidpad and telemetry at 5/30 m/s, plus friction-circle utilization. Their labels describe those runs, not the single setting in the current MLX.

### Interpretation and limitations

Saturation alone models neither mechanical wheel lock nor a real tyre's post-peak force drop.

## V04 · Load transfer

### Problem and decision

Distribute contact capacity differently during acceleration, braking and cornering.

### Implementation

Longitudinal/lateral transfer uses previous accelerations, and lateral stiffness depends on Fz. Slalom and standstill scenarios are expanded.

**Source:** [CuatroruedasV4_simulacion_transferencia_pesos.m](Dynamics/Source%20Exports/CuatroruedasV4_simulacion_transferencia_pesos.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

Nine figures retain wheel loads, stiffness, utilization, skidpad and slalom. Tests are labelled at 5 and 14 m/s. Vertical equilibrium and load response are internal consistency checks.

### Interpretation and limitations

Load transfer is quasi-static: dynamic suspension, roll and pitch are not introduced.

## V05 · Lateral loss under excess traction demand

### Problem and decision

Show how excessive driving demand degrades rear-axle guidance capacity.

### Implementation

eta_slip provides per-wheel memory and additional rear lateral loss when demand exceeds capacity. Recovery is progressive.

**Source:** [CuatroruedasV5_simulacion_deslizamiento_longitudinal.m](Dynamics/Source%20Exports/CuatroruedasV5_simulacion_deslizamiento_longitudinal.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

V5_Slip_Tests retains one figure and three drift/skidpad/slalom videos. They are visual evidence of the approximate model.

### Interpretation and limitations

The historical filename does not imply physical slip ratio: wheel omega and rotational inertia are absent.

## V06 · Individual wheel-frame calculations

### Problem and decision

Express contact velocities and forces in each wheel's oriented frame.

### Implementation

vxw and vyw are projected into wheel coordinates while retaining per-wheel forces, saturation, loads and lateral-capacity loss.

**Source:** [CuatroruedasV6_dinamica_indiv_rueda.m](Dynamics/Source%20Exports/CuatroruedasV6_dinamica_indiv_rueda.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

Code additions and separately published results are retained. There is no independent V6 metrics dataset; V5/V8 values are not reassigned to it.

### Interpretation and limitations

The delta-atan2(vy_local,vx_local) convention needs future review for possible double introduction of delta. Publication does not alter the physics.

## V07 · Separate manoeuvre scripts

### Problem and decision

Separate manoeuvres and presentation from the core in preparation for modular architecture.

### Implementation

External helpers are placed in Ensayos; previous-step memories still enter the dynamic step as additional arguments.

**Source:** [CuatroruedasV7_estructurado.m](Dynamics/Source%20Exports/CuatroruedasV7_estructurado.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

The file records the pre-normalization interface. Current helpers target V8 and do not provide a complete historical V7 environment.

### Interpretation and limitations

Its dynamic step requires ax_prev, ay_prev and eta_prev; the current straight-line test expects only z,u,p,dt. Full execution against current dependencies is not promised.

## V08 · Approximate lock, recovery and plant interface

### Problem and decision

Distinguish normal saturation from capacity loss under excessive braking and prepare controller integration.

### Implementation

A hysteretic mode adds speed-dependent capacity, rapid release recovery and zero lateral force during locking. Memories move into the 20-component z, leaving four inputs and two outputs.

**Source:** [CuatroruedasV8_bloqueo_ruedas.m](Dynamics/Source%20Exports/CuatroruedasV8_bloqueo_ruedas.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

Evidence includes stopping after acceleration, a 50 ms brake release, two turns after 4 m of braking, and before/after state-interface comparisons. The straight-line record reaches 35.002 m/s and ends at 7.472 s including acceleration and braking; this is not braking time alone.

### Interpretation and limitations

The mode does not calculate physical lock. ABS/TCS and independent wheel actuation are absent. Hybrid V8 adds Pure Pursuit without changing the plant.

## V09 · Curvature-based speed planner

### Problem and decision

Accelerate on straights and slow before corners instead of following the first hybrid's constant speed reference.

### Implementation

Curvature limits, v² sweeps, periodic profile queries and a longitudinal PI are combined. Campaigns use 14/18/22/26, then 6/10/14/18/22 m/s.

**Source:** [Prueba_hibrida_V9_PurePursuit_animada.m](minor%20improvements/Trajectory/Prueba_hibrida_V9_PurePursuit_animada.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

All five animated cases complete laps in 44.164, 31.628, 30.436, 30.432 and 30.432 s. Raising the cap above 14 m/s adds little here because curvature constrains the profile.

### Interpretation and limitations

Current non-animated V9 has six cases but 2×2 plot layouts; the limitation is documented. Animated five-case V9 is the recommended entry point.

## V10 · Stress circuit and abrupt driver demands

### Problem and decision

Expose plant limits with more demanding corners and rapid throttle/brake application.

### Implementation

The 631.56 m circuit has fourteen corners, a chicane, a 90° R4 m corner after a 172 m straight, and a 70° R3.5 m corner. Maximum targets use exponential application: 95% in 90 ms for acceleration and 60 ms for braking.

**Source:** [Prueba_hibrida_V10_Estres_14_curvas.m](minor%20improvements/Trajectory/Prueba_hibrida_V10_Estres_14_curvas.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

Campaigns at 6/10/14/18/22 and 15/20/25/30/35 m/s are retained. At 35 m/s: 51.384 s, 1.263 m maximum error, 12.276% approximate lock time, 0% CG outside. All five cases in both campaigns complete a lap.

### Interpretation and limitations

Completion does not establish universal stability. Utilization and locking belong to the simplified model; no ESC modulates demand.

## V11 · Demanding speed mapping and 3D visualization

### Problem and decision

Reduce corner-entry speed less and start braking later without changing the plant.

### Implementation

ayMax=11, axFreno=12 m/s² and anticipacionPI=0; axAcel remains 6. A V10 baseline comparison and a single-car 35 m/s 3D variant are retained.

**Source:** [Prueba_hibrida_V11_Mapeo_limite.m](minor%20improvements/Trajectory/Prueba_hibrida_V11_Mapeo_limite.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

At 35 m/s: 47.680 s, 0.776 m maximum error, 19.869% lock time and 0% CG outside. Planned braking starts 25.5 m later on the initial straight. Current caps are 25/30/32/35/40 m/s; the 40 case reaches only 37.405 m/s peak vx.

### Interpretation and limitations

The improvement is scenario-specific and increases approximate locking. The 3D display retains planar physics and does not add wheel rotation.

## V12 · Extreme acceleration demand

### Problem and decision

Request more driving force more rapidly even if corner-exit tracking deteriorates.

### Implementation

Maximum driving-force request rises from 2500 to 5000 N and tauAcel drops from 0.030 to 0.010 s, reaching 95% in about 30 ms. Braking, mapping, circuit, tracking and plant equations are unchanged.

**Source:** [Prueba_hibrida_V12_35ms_3D_Aceleracion_agresiva.m](minor%20improvements/Trajectory/Prueba_hibrida_V12_35ms_3D_Aceleracion_agresiva.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

### Simulations and results

Lap time is 149.036 s; maximum error 4.347 m; RMS 1.258 m; CG outside 18.103%. Minimum rear lateral factor drops from 0.153 to 0.078. Rear longitudinal excess during acceleration rises from 49.664% to 98.556%. The complete MP4 lasts 149.133 s at 15 fps.

### Interpretation and limitations

This is not a performance improvement. It is an extreme adhesion-loss scenario for future stability-control evaluation. Track exits are neither hidden nor corrected through physical-model changes.

## Development after V12

These are named integration milestones, not invented V13–V20 releases. V1–V12 retain their original chronology.

| Milestone | Decision and outcome | Evidence |

|---|---|---|

| Block extraction and force control | Separate functions; add force-based ABS and rear TC, emergency priority and equal rear motor force | [Modular results](../Results/Complete%20Loop/Modular_Integration/README.md#section-1) |

| Pure Pursuit refinement | Shorter lookahead reduces premature corner cutting; does not add stability control | [Tracking adjustment](../Results/Complete%20Loop/Modular_Integration/README.md#section-6) |

| Longitudinal eta experiment | Applying old lateral-loss eta to Fx exposed excessive persistent loss; rejected as final law | [Experiment](../Results/Complete%20Loop/Modular_Integration/README.md#section-2) |

| Pacejka V1 | Add wheel rotation and longitudinal force–slip law, initially including braking | [V1 results](../Results/Complete%20Loop/Modular_Integration/README.md#section-5) |

| Combined Pacejka V2 | Lateral curve and uncalibrated combined-slip weights fail the circuit; version discarded | [V2 results](../Results/Complete%20Loop/Modular_Integration/README.md#section-3) |

| Traction-only selection | Keep Pacejka only for rear driving slip; recover historical braking | [Selected branch](../Results/Complete%20Loop/Modular_Integration/README.md#section-8) |

| Slip-model audit | Eight ablations show that pure lateral Magic Formula itself is not the demonstrated cause of V2 failure | [Study](../Results/Dynamics/Tire_Model_Study/README.md) |

| Ackermann, 23 Nov | Individual front angles and corrected historical slip-angle geometry; 47.132 s controlled lap | [Geometry checks](../Results/Dynamics/Ackermann/README.md) |

| Sensors, 26 Nov | Add lateral acceleration and equivalent steering measurement; 20,000-sample checks | [Sensor checks](../Results/Supporting%20Systems/Sensors/README.md) |

| EKF, 26 Nov | Extend to seven states; preserve prediction/GPS-correction method | [Estimator checks](../Results/Supporting%20Systems/Estimator/README.md) |

| Full loop, 26 Nov | External adapters keep all thirteen block functions unchanged; tune residual Q; 47.370 s controlled lap | [Full-loop results](../Results/Complete%20Loop/Closed_Loop/README.md#section-1) |

| Modulated ABS, 27 Nov | Independent release/hold/rebuild; TC on in both comparison cases; 47.294 s controlled lap | [New evidence](../Results/Controllers/Modulated_ABS/README.md#section-1) |

Physical limits and rejected alternatives are retained explicitly. Current full-loop videos must not be relabelled as evidence for earlier tyre models, and earlier 3D videos do not imply a new 3D estimated-loop run.

**ESC V1, 28 November:** selective-braking control evaluated in a 13 m-transition manoeuvre, with 1.88° maximum controlled sideslip and three cone contacts. [Evidence](../Results/Controllers/ESC_V1_13m/README.md).

**33-corner complete loop, 28 November:** sensors/EKF and ABS/TC/ESC complete in 191.074 s; +0.56% versus perfect state. [Integration, results and academic scope](Controllers/Validation.md#section-3).

## Portable core, 3 December

The flat core and external scenario preserve all 30 history fields exactly and the 47.168 s lap. Emergency is integrated with one final ABS application. [Implementation and validation](README.md#section-2).

## Historical V12 hand-off: items pending at that stage

The next phase keeps the plant frozen and assembles the block architecture. Yaw reference, estimation signals, wheel-force allocation, actuator limits and coordination must be defined. Slip-based ABS/TCS still require wheel angular speed, radius/inertia and a force–slip law. Slip-angle convention, lock-mode assumptions and adhesion parameters need review/calibration before conclusions are extended to a real vehicle.

This is the historical hand-off, not the current completion checklist. The subsequent block integration, controllers and portable interface are described in the linked development areas.

## Covariance, motor coordination and ESC V3, 4–6 December

Nonmonotonic 33-corner Q/R sweeps prompted checks of estimator/controller interaction. Source/replay audits excluded an unintended portable-control change. Removing positive motor demand during selective braking strongly improved progress. Position Q input `.08` was corrected to `.02`, after which yaw-sigma `.00001` completed CG-contained with motor cut. A matched yaw-sigma `.0001` comparison then introduced speed-dependent entry/release thresholds: V3 completed in 198.912 s with 1.494 m maximum CG error, versus 207.552 s and 6.186 m with fixed thresholds. [Decision, implementation and limitations](Controllers/ESC/README.md#esc-v3-speed-dependent-activation-6-december).

## Selected V3 and Q/R — 8 December

The user promotes the latest speed-dependent ESC V3 and motor-cut coordinator to the selected portable reference, with Q sigma `[.02 .02 .0001 .01 .01]` and R sigma `[.85 .85]`. Sensor noise, estimator internals and the current physical equations remain unchanged. The earlier November calibration remains historical evidence. [Current configuration](../Current%20State/README.md) · [Selection check](../Results/Complete%20Loop/Selection_V3_2026_12_08/README.md).

## 8 December 2026 — academic completion

The frozen V3/Q-R reference completes the final 14-corner full loop in 47.530 s, maximum CG error 0.489 m and no CG departures. The final report, editable LaTeX sources and 38-slide presentation are packaged for submission. [Final evidence](../Results/Complete%20Loop/Final_14_2026_12_08/README.md) · [Delivery](../Results/Final_Delivery/README.md). Research limitations and historical failures remain documented; they are not outstanding academic implementation tasks.
