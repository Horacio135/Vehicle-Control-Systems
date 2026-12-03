# Minor improvements

[Project](../README.md) · [Completed base code](../base%20code) · [Main development and decisions](../Documentation/README.md) · [Results](../Results/README.md)

This section records auxiliary project work supporting the main development of the vehicle dynamics and ABS/TC/ESC. The completed teaching code is stored separately in **base code**, without exercise prose or native Live Scripts. This directory contains project documentation, not copies of the practices.

| Auxiliary work | Project change | Implementation or evidence |
|---|---|---|
| Reference-speed mapping | Replace a constant target with a curvature-limited, periodic acceleration/braking profile | [Current integration source](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Current%20State/Integracion_estado_actual.m), `planificarVelocidad`; [V9 additions](Trajectory/History/Source%20Exports/Prueba_hibrida_V9_PurePursuit.additions.m) |
| Pure Pursuit calibration and connection | Tune speed-dependent lookahead and supply the estimated pose and longitudinal speed | [Lateral tracking block](../Current%20State/controlLateral.m); [configuration](https://github.com/Horacio135/Vehicle-Control-Systems/blob/56c1c752950ceb414cd42f2c798f8dbec8c28c5f/PROJECT/Current%20State/Configuracion/configuracionSoloTraccion.m) |
| Demanding test circuits | Build linked corners, straights, chicanes and repeated manoeuvres with known geometry | [14-corner integration](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Current%20State/Integracion_estado_actual.m); [33-corner generator](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Current%20State/Ensayos_circuito_extremo/generarCircuitoExtremo.m) |
| Measurement channels | Add lateral acceleration and measured steering, with explicit sampling and unavailable-data handling | [Sensors](../Current%20State/sensores.m) |
| State-estimation adaptation | Expand the inherited estimator to the states needed by the manoeuvres and make covariance choices traceable | [Estimator](../Current%20State/estimador.m); [Q studies](Estimation/Analysis.md) |
| Integration and interfaces | Connect measured/estimated signals to the existing blocks and maintain controller-owned memories separately from simulated sensors | [Adapter](https://github.com/Horacio135/Vehicle-Control-Systems/blob/56c1c752950ceb414cd42f2c798f8dbec8c28c5f/PROJECT/Current%20State/adaptarEntradaControl.m); [capacity interface](https://github.com/Horacio135/Vehicle-Control-Systems/blob/56c1c752950ceb414cd42f2c798f8dbec8c28c5f/PROJECT/Current%20State/estimarCapacidadControl.m) |
| Visualization and reproducibility | Add 2D/3D views, measured-versus-estimated overlays, video export and configuration-specific result records | [Recorded results](../Results/README.md); [reproduction tools](../Tools/README.md) |

## Source areas

- [Trajectory history](Trajectory/History/README.md): former hybrid tests and historical speed-map scenarios.
- [Estimation analysis](Estimation/Analysis.md) and sensing history: channel and estimator adaptations.
- Simulation/Scenarios: six recent Q/R specifications sharing one implementation.

## Reference-speed mapping

The planner assigns a speed bound to each path segment from its curvature and the selected lateral-acceleration budget:

$$v_{\mathrm{curve}}=\sqrt{a_{y,\max}/|\kappa|}.$$

Straight segments use the configured speed cap. A backward pass propagates the braking requirement before corners; a forward pass restricts acceleration after them. Both operate on squared speed:

$$v_i^2\leq v_{i+1}^2+2a_{\mathrm{brake}}\Delta s_i,\qquad
v_{i+1}^2\leq v_i^2+2a_{\mathrm{accel}}\Delta s_i.$$

The passes include the closing segment and iterate until the periodic profile converges. This allows braking preparation before a corner and acceleration along the exit and straights. The limits are planning assumptions; the vehicle plant can transmit less force or reach a lower speed.

`consultarPerfil` and the equivalent lookup in the integration scripts wrap travelled path position with `mod(s,longitud)` and interpolate squared speed. This is needed from the first lap, including the start/finish transition. Reference anticipation is a separate parameter from Pure Pursuit lookahead.

| Setting | Historical V9 | Published current configuration |
|---|---:|---:|
| Lateral planning limit | 6 m/s² | 11 m/s² |
| Acceleration planning limit | 2.5 m/s² | 6 m/s² |
| Braking planning limit, positive magnitude | 3.5 m/s² | 12 m/s² |
| Reference anticipation | 0.30 s | 0 s |

These values come from the linked source files and describe those configurations. Other historical stress tests use their own settings. The V10–V12 comparisons in [Results](../Results/README.md) show why a more demanding speed/force request cannot be equated with a better lap.

## Speed-dependent Pure Pursuit

The inherited P4 code already uses a speed-dependent preview distance. The project retains that mechanism, retunes its parameters and connects it to the estimated state:

$$L_d=L_{d0}+k_L\max(v_x,0).$$

Here, “dynamic” refers to scheduling the preview with speed. The target point determines the heading error and geometric steering request. The main vehicle model and stability supervisor determine the resulting physical response.

| Lookahead calibration | Base P4 code | Published current configuration |
|---|---:|---:|
| `Ld0` | 2 m | 1 m |
| `kLd` | 0.30 s | 0.15 s |
| Preview at 20 m/s | 8 m | 4 m |
| Preview at 35 m/s | 12.5 m | 6.25 m |

The shorter current preview produces a more local steering request. Its suitability depends on curvature, speed and estimation quality; it does not guarantee cone clearance. Target re-anchoring to the nearest path point also exists in the [base P4 code](../base%20code/P4_tracking_reference.m) and is retained. Neither feature is presented as a newly invented control law. The project contribution here is the calibration, interface adaptation and evaluation in its circuits.

The steering correction produced by ESC remains documented in the main [control development](../Controller%20Development/ESC/Selective_Braking_Theory.md). This section does not redefine ABS, TC or ESC.

## Other supporting changes

**Sensors and estimation.** The sensor block exposes GPS position, planar acceleration, yaw rate and optional measured steering. Lateral acceleration and steering were added to the integration with explicit availability flags; absent data is not silently replaced with zero. The extended EKF uses seven states, `[X,Y,psi,vx,vy,ay,delta]`. Its longitudinal acceleration and yaw-rate outputs retain the measured channels; the extension does not estimate every sensor bias. Q/R are estimator-confidence parameters and remain separate from the noise generated by the sensors. Covariance choices and failures are documented with their corresponding runs.

**Interfaces.** External adapters supply the controller's expected fields and predicted capacity without passing true internal tyre memories off as sensor measurements. The closed loop separates the simulated physical state used for evaluation from the estimated state used for control. This interface work supports the main controller design; its force laws remain in the main control sections.

**Test stimuli and presentation.** Circuit geometry, cone placement, different reference-speed caps and rapid driver-demand application make the model's limits observable. Native MATLAB graphics and video export provide 2D and 3D recordings, including actual/estimated pose overlays. These displays retain planar physics. Histories, metrics and videos are linked to their own source/configuration; visualization changes do not constitute new physical results.

**Publication and reproduction.** Teaching prose is excluded even when a previous export converted it into MATLAB comments. Genuine code-cell comments are retained. Historical V1–V12 additions refer to the single P2 source under **base code**, and reconstruction is hash-checked. [Tools](../Tools/README.md#source-only-publication) explains the source-only checks and reproduction.

## Scope and evidence

The core physical equations, tyre models, load transfer, Ackermann implementation and ABS/TC/ESC laws are described in [Documentation](../Documentation/README.md) and their linked source blocks. This page organizes the supporting work around them. It neither reruns the simulations nor attributes recorded improvements to a single parameter without a controlled comparison. All numerical results retain the limitations stated in [Results](../Results/README.md).
