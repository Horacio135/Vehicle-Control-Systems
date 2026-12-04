# Minor improvements — enabling the core project

[Project](../../README.md) · [Completed base code](../../base%20code) · [Main development and decisions](../README.md#section-1) · [Results](../../Results/README.md)

This section records auxiliary project work supporting the main development of the vehicle dynamics and ABS/TC/ESC. The completed teaching code is stored separately in **base code**, without exercise prose or native Live Scripts. These changes make the main project testable and allow its operating limits to be explored; they are not a separate claim of vehicle-dynamics or stability-controller development.

| Auxiliary work | Project change | Implementation or evidence |

|---|---|---|

| Reference-speed mapping | Replace a constant target with a curvature-limited, periodic acceleration/braking profile | [Historical planner source](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Current%20State/Integracion_estado_actual.m), `planificarVelocidad`; [V9 additions](Trajectory/Prueba_hibrida_V9_PurePursuit.additions.m) |

| Pure Pursuit calibration and connection | Tune speed-dependent lookahead and supply the estimated pose and longitudinal speed | [Lateral tracking block](../../Current%20State/controlLateral.m); [configuration](https://github.com/Horacio135/Vehicle-Control-Systems/blob/56c1c752950ceb414cd42f2c798f8dbec8c28c5f/PROJECT/Current%20State/Configuracion/configuracionSoloTraccion.m) |

| Demanding test circuits | Build linked corners, straights, chicanes and repeated manoeuvres with known geometry | [14-corner integration](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Current%20State/Integracion_estado_actual.m); [33-corner generator](https://github.com/Horacio135/Vehicle-Control-Systems/blob/f6297ceb581373dfe2cbe942dca34fd9cf5a44ac/PROJECT/Current%20State/Ensayos_circuito_extremo/generarCircuitoExtremo.m) |

| Visualization and reproducibility | Add 2D/3D views, measured-versus-estimated overlays, video export and configuration-specific result records | [Recorded results](../../Results/README.md); [reproduction tools](../../Tools/README.md) |

## Source areas

- [Trajectory history](Trajectory/README.md#section-1): former hybrid tests and historical speed-map scenarios.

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

These values come from the linked source files and describe those configurations. Other historical stress tests use their own settings. The V10–V12 comparisons in [Results](../../Results/README.md) show why a more demanding speed/force request cannot be equated with a better lap.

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

The shorter current preview produces a more local steering request. Its suitability depends on curvature, speed and estimation quality; it does not guarantee cone clearance. Target re-anchoring to the nearest path point also exists in the [base P4 code](../../base%20code/P4_tracking_reference.m) and is retained. Neither feature is presented as a newly invented control law. The project contribution here is the calibration, interface adaptation and evaluation in its circuits.

The steering correction produced by ESC remains documented in the main [control development](../Controllers/ESC/README.md#section-2). This section does not redefine ABS, TC or ESC.

## Other supporting changes

**Sensors and estimation.** The sensor block exposes GPS position, planar acceleration, yaw rate and optional measured steering. Lateral acceleration and steering were added to the integration with explicit availability flags; absent data is not silently replaced with zero. The extended EKF uses seven states, `[X,Y,psi,vx,vy,ay,delta]`. Its longitudinal acceleration and yaw-rate outputs retain the measured channels; the extension does not estimate every sensor bias. Q/R are estimator-confidence parameters and remain separate from the noise generated by the sensors. Covariance choices and failures are documented with their corresponding runs.

**Interfaces.** External adapters supply the controller's expected fields and predicted capacity without passing true internal tyre memories off as sensor measurements. The closed loop separates the simulated physical state used for evaluation from the estimated state used for control. This interface work supports the main controller design; its force laws remain in the main control sections.

**Test stimuli and presentation.** Circuit geometry, cone placement, different reference-speed caps and rapid driver-demand application make the model's limits observable. Native MATLAB graphics and video export provide 2D and 3D recordings, including actual/estimated pose overlays. These displays retain planar physics. Histories, metrics and videos are linked to their own source/configuration; visualization changes do not constitute new physical results.

**Publication and reproduction.** Teaching prose is excluded even when a previous export converted it into MATLAB comments. Genuine code-cell comments are retained. Historical V1–V12 additions refer to the single P2 source under **base code**, and reconstruction is hash-checked. [Tools](../../Tools/README.md#source-only-publication) explains the source-only checks and reproduction.

## Scope and evidence

The core physical equations, tyre models, load transfer, Ackermann implementation and ABS/TC/ESC laws are described in [Documentation](../README.md#section-1) and their linked source blocks. This page organizes the supporting work around them. It neither reruns the simulations nor attributes recorded improvements to a single parameter without a controlled comparison. All numerical results retain the limitations stated in [Results](../../Results/README.md).

## Why the enabling improvements were necessary

Historical V1–V12 rationale; implementation and later superseding choices are described above. These dated decisions are not new claims about the current controller.

### From isolated manoeuvres to a circuit

Pure Pursuit from coursework practice 4 exposed the plant to inside/outside corners and straights without rewriting its physics. Independent copies protected the originals. Animations use simulated positions and yaw; the velocity arrow transforms vx/vy into global coordinates.

### Plan speed before controlling it

A constant speed reference was unsuitable for comparing straights and corners. V9 constructs a curvature-based profile and propagates acceleration/braking bounds around a closed circuit. The PI follows that profile. A speed cap differs from achieved speed: several high V9 caps yield nearly identical laps because curvature dominates.

### Make the demand expose the limits

V10 expands the track from eight to fourteen corners, adds a chicane and tight 90°/70° corners, and places a 172 m straight before the first major braking event. The driver requests maximum force with rapid exponential application rather than an ideal step. Saturation and approximate locking remain visible instead of being hidden by a stability controller.

### Brake later without changing the plant

V11 raises ayMax from 8 to 11 and axFreno from 8 to 12 m/s², removing 0.10 s of extra anticipation. “Brake less” means a smaller speed reduction approaching corners, not lower maximum brake force. At 35 m/s, planned braking starts 25.5 m later on the first straight. Lap time improves from 51.384 to 47.680 s while approximate lock time rises from 12.276% to 19.869%. A more optimistic plan can work here without being universally feasible.

### Separate 3D visualization from 3D physics

Native graphics were chosen instead of adding a library or a mechanically different vehicle. The body has visual volume and the camera follows yaw, but roll, pitch and wheel rotation are not invented. MP4s render recorded histories; frame rate and the final frame can add a small fraction of a second to their duration.

The video workflow was: calculate/save history, disable the interactive timer, update the scene at regular instants, obtain figure frames with `getframe`, encode MPEG-4 using `VideoWriter`, and check duration/readability with `VideoReader`. The figure and timer are closed afterwards. This renders the application's own figure rather than continuously recording the desktop. Cones can be grouped by colour into fewer graphics objects while preserving geometry; this does not alter simulated states. V11 3D uses 30 fps and V12 uses 15 fps, both at real-time playback speed.

### Extreme acceleration in V12

Maximum driving-force demand rises from 2500 to 5000 N and tauAcel drops from 0.030 to 0.010 s. Braking, mapping, circuit and plant equations remain unchanged. Lap time deteriorates to 149.036 s and maximum error grows to 4.347 m. Rear longitudinal demand exceeds capacity in 98.556% of accelerating samples, versus 49.664% in the baseline. This is a stress condition for future coordination, not a performance improvement.

## Contribution to the main objectives

Speed mapping creates repeatable acceleration and braking demands, making ABS/TC comparisons meaningful. Demanding circuits and tracking calibration expose rear-grip/stability limits; high-speed sections exercise ESC recovery. Visualization makes interventions and estimator errors inspectable. Each improvement is justified by the test it enables and links to its implementation and results; it is not presented as an independent core controller.

Sensor/estimator block development is documented in [Sensing and Estimation](../Sensing%20and%20Estimation/README.md#section-1), rather than classified as a minor improvement. Earlier links in the historical record remain evidence of that stage.

## Current placement of the enabling logic

The portable core consumes a prepared route and periodic speed profile. The local Circuito_14_curvas.mlx owns the route generator, planner and renderer and calls FS_Horacio once; that scenario is intentionally excluded from GitHub by the publication scope. Historical source links above expose earlier planner/scenario implementations, not another current planner hidden inside FS_Horacio. Current Pure Pursuit and driver behaviour are detailed in [Controllers](../Controllers/README.md#current-nominal-control-longitudinal-demand). Their tuning and test references belong here as enabling work; the core controller implementations remain in Current State.
