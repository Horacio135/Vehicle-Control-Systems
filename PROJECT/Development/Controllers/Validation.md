<a id="section-1"></a>

# Validation and recorded protocols

[Controllers](README.md#section-1) · [Selected reference](../../Current%20State/README.md) · [Results](../../Results/README.md)

The selected package was replayed after reorganization: 47.168 s with sensing/estimation and 47.112 s with direct state. The ESC V2 tractor-support block remains a separate experiment.

Earlier packages are restored from the clean Git source reference in [recorded_scenarios.json](recorded_scenarios.json), preserving their exact control/estimator versions instead of duplicating complete folders:

```matlab

addpath('PROJECT/Tools');

runHistoricalScenario('complete_loop_33');

```

Other IDs are `selective_esc_moose`, `tracking_moose`, `abs14_before_steering` and `initial_plant_template`. The restoration creates a temporary local code copy and restores MATLAB's previous path afterwards. Full Git history is required; use `git fetch --unshallow` for a shallow clone before restoring historical sources.

[Moose tracking](Validation.md#section-5), [selective ESC moose](Validation.md#section-4) and [33-corner integration](Validation.md#section-3) retain their historical assumptions. Their recorded results must not be relabelled as tests of the latest selected controller.

---

<a id="section-2"></a>

> Historical protocol from the clean source snapshot `f6297ceb581373dfe2cbe942dca34fd9cf5a44ac`. Folder names and commands below refer to that restored snapshot. Use the [validation index](Validation.md#section-1) for the current layout.

## Extreme 33-corner scenarios

[Results and comparisons](../../Results/Complete%20Loop/Extreme_33_Corners/README.md#section-1) · [Design rationale](Validation.md#section-3)

This dedicated harness integrates ESC V1 with both perfect state and the complete noisy sensing/EKF loop. It reuses the existing core `Control`, `Dinamica`, `Configuracion`, `Sensores` and `Estimacion` directories in Current State; none of those eighteen files changed. Do not add historical folders recursively to the MATLAB path.

### Recommended: complete estimated loop

From the repository root in MATLAB R2026a:

```matlab

run(fullfile('PROJECT','Current State','Ensayos_circuito_extremo', ...

    'Lazo_completo_sensores_estimador','Ejecutar_lazo_completo_33.m'));

run(fullfile('PROJECT','Current State','Ensayos_circuito_extremo', ...

    'Lazo_completo_sensores_estimador','Verificar_lazo_completo_33.m'));

addpath(fullfile('PROJECT','Current State','Ensayos_circuito_extremo','Lazo_completo_sensores_estimador'));

Renderizar_lazo_completo_33_2D;

```

The renderer can also use the published MAT when no new local simulation exists. Results of new runs go to `Current State/Resultados/Lazo_completo_33_curvas`, preserving published evidence. The default fourteen-corner MATLAB script is still a separate ABS comparison; it has not silently gained ESC.

### Other retained scenarios

- `Ejecutar_circuito_extremo.m`: four perfect-state cases, no aids / ABS only / TC only / ABS+TC+ESC. The first three terminate on loss of control; no restart or pose reset.

- `Comparacion_cenital_ESC/Ejecutar_circuito_extremo.m`: ABS+TC in both cases, with/without ESC. A temporary driver recovery manoeuvre permits continuation after loss of control. Once recovered, the original aggressive profile is restored without a permanent low-speed cap. The final run requires a return inside the lane before completion.

- `Comparacion_cenital_ESC/Renderizar_cenital.m`: fixed top-down whole-track view, x8. Reads newly generated histories or reconstructs the saved context from two case MATs.

- `Comparacion_cenital_ESC/Renderizar_telemetria_ESC.m`: perfect-state controlled car in 2D/3D, x1, with intervention, force and capacity plots. These videos do **not** include sensors/EKF. Pass `'2D'` or `'3D'`; the 3D scene is a visual extrusion of planar dynamics.

The track, profile and original Pure Pursuit law are common. `solicitarCorreccionESC` preserves the original ESC reference, activation, gains, wheel selection and ramps; it exposes the selective brake request before ABS. `coordinarAyudasExtremo` combines nominal and selective braking, then applies one final ABS modulation. During ESC intervention motor demand is removed because the plant rejects mixed driving/braking wheel signs. The external longitudinal anti-windup is unchanged between compared controlled cases.

Control in the complete loop receives only estimates. The capacity adapter uses controller-owned memories rather than true tyre memories; ground truth is reserved for sensor synthesis, the declared known initial condition, evaluation and rendering. No obstacles are present, so emergency control is inactive.

MATLAB source identifiers/comments and original recorded labels remain Spanish. Surrounding documentation is English.

---

<a id="section-3"></a>

> Historical protocol from the clean source snapshot `f6297ceb581373dfe2cbe942dca34fd9cf5a44ac`. Folder names and commands below refer to that restored snapshot. Use the [validation index](Validation.md#section-1) for the current layout.

## Extreme circuit, ESC integration and complete-loop interpretation

[Results](../../Results/Complete%20Loop/Extreme_33_Corners/README.md#section-1) · [Runnable harness](Validation.md#section-2)

### Keep the physical model fixed and expose control limits

The new circuit has 33 curves over 4,908.2 m: linked fast bends, chicanes, hairpins, tight direction reversals and long straights. Tangent-connected straight/arc primitives preserve continuity. Reference speed is capped at 40 m/s with the same demanding curvature plan in each comparison. Longitudinal requests retain the rapid existing ramps and 5,000 N limits. Pure Pursuit retains `Ld0=1`, `kLd=0.15`; the shorter experimental moose-test setting is not used.

The existing force-based TC and modulated ABS remain the academic design, not unfinished production slip regulators. The eighteen dynamics/control/configuration/sensing/estimation files are byte-identical to the previous current package. Existing fourteen-corner and moose benchmarks remain distinct instead of being silently overwritten.

### Coordinate one final ABS pass

ESC V1 originally applied ABS internally to its own selective request, while the moose driver could not request ordinary braking. A circuit needs normal braking too. The new external `solicitarCorreccionESC` exposes the same reference, thresholds, gains, wheel choice and force ramps before ABS. `coordinarAyudasExtremo` combines nominal and selective braking and applies one final ABS call. This avoids two independent modulators in series or dropping the driver's braking request. Its pre-ABS ESC law was compared with the original controller.

The plant rejects simultaneous positive/negative wheel demands. Motor demand is therefore removed while selective ESC braking is active; rear driving forces remain equal. The longitudinal integrator is frozen and its actuator memory cleared during this removal to avoid accumulating unused driving demand. This is external coordination, not a changed ESC yaw law. No active steering correction has been added.

### Separate failure observation from driver recovery

The four-case perfect-state test terminates on severe loss of control and preserves all failures. A separate visualization compares ABS+TC with and without ESC while explicitly adding a temporary driver recovery manoeuvre. The original aggressive plan resumes after each recovery. The no-ESC completion time includes repeated off-track excursions; it is not a legal racing lap or a pure ESC performance comparison. No state is teleported, restarted or clamped to a target trajectory.

### Complete the estimated loop without reducing measurement noise

The same 33-corner scenario was then connected to the current sensors and EKF. Planning uses estimated position and the controls use estimated motion plus controller-owned capacity memories; true tyre memories are not measurements. Q remains `diag([.001 .001 .00001 .003 .003].^2)`, with GPS 0.5 m, x/y acceleration 0.2 m/s², gyro 0.01 rad/s and steering 0.1 degrees. Seed 1 and existing initialization are retained. No obstacles are present, so the emergency path is inactive.

The full loop completes in 191.074 s versus 190.006 s with perfect state (+0.56%). Maximum actual path error increases by 7.46 cm to 0.504636 m; position estimation RMSE is 0.153999 m. ESC intervention time rises by 4.162 s (+19.93%), not necessarily the same percentage of energy or force. Both noise and replacement of true capacity inputs with their internal prediction contribute to this comparison. Repeating random seeds and targeting individual manoeuvres are still needed for robustness evidence.

### Interpret force gaps correctly

In traction, the force request is converted to motor torque `T=R*F_req`; wheel acceleration satisfies `I*omega_dot=T-R*Fx`, and contact Fx comes from longitudinal Pacejka. The plant subsequently limits total motor power to 60 kW. Thus a request can exceed the sustained motor force, approximately `P/v` without wheel acceleration or slip. This is about 1,500 N at 40 m/s. Wheel inertia adds transient response; it is not a universal transport delay. In braking, combined lateral demand can scale Fx through the existing friction circle even after ABS limits longitudinal demand. Telemetry separates nominal, aid-corrected and transmitted forces; adding those in wheel coordinates is not the same as net chassis force.

### Defensible conclusion and academic scope

> The model qualitatively reproduces the main adhesion-loss phenomena and the coordinated action of the driving aids. Its results are physically plausible within the adopted assumptions, while quantitative agreement with a particular real vehicle would require parameter identification and experimental validation.

Experimental tyre identification and replacing force-based ABS/TC with production wheel-slip regulation are outside the stated academic scope. They are limitations, not required unfinished implementation. Component tests, emergency verification, the final integrated run and report/presentation packaging close the required academic work. Multiple noise seeds, further estimator-consistency studies and broader emergency campaigns are optional future research, not unfinished delivery tasks. A successful simulated lap alone does not validate real-world vehicle dynamics.

---

<a id="section-4"></a>

> Historical protocol from the clean source snapshot `f6297ceb581373dfe2cbe942dca34fd9cf5a44ac`. Folder names and commands below refer to that restored snapshot. Use the [validation index](Validation.md#section-1) for the current layout.

## Selective-braking ESC V1 scenario

[Current package](../../Current%20State/README.md) · [Results and approved video](../../Results/Controllers/ESC_V1_13m/README.md) · [Theory](ESC/README.md#section-2)

```matlab

cd(fullfile('PROJECT','Current State','Ensayos_ESC'))

run('Ejecutar_alce_ESC.m')

% Run the entire MATLAB script: comparison, then a 2D rendering.

```

The scenario uses 13 m lane-change transitions, 4 m displacement, a 10 m offset straight, a 3 m corridor and a 20 m/s initial speed and reference. Pure Pursuit keeps the package's original parameters. The speed driver uses its maintenance PI, with negative requests suppressed. ESC V1 alone can request braking and removes propulsion while its wheel-braking intervention releases. External anti-windup freezes the speed integrator during that override; the longitudinal-controller source is unchanged.

Sensors and the estimator are bypassed explicitly. State and tyre-capacity memories are known in this benchmark. It is not a covert perfect-state fallback inside the estimated loop. The ESC operates on yaw-rate error and sideslip, with selective wheel braking followed by the existing ABS.

The two cases share all scenario parameters and differ only in ESC use. The uncontrolled car aborts after loss of control; the controlled car completes but still contacts three cones. See the full geometric verification in the results.

Future runs write to `Current State/Resultados/Alce_02_ESC_V1_transiciones_13m_2026-11-28`. Published evidence is stored separately in `PROJECT/Results/ESC_V1_13m`. To reproduce the selected 3D view, open that results directory's `Visualizacion_3D_ESC_V1_13m.m`; it replays the stored data without rerunning the plant.

At this historical stage, the dedicated test used `Control/controlESC.m` and `Configuracion/configuracionESC.m`; the default fourteen-corner `controlTotal` loop did not yet call that ESC. The test did not alter dynamics, nominal controller equations, ABS/TC, sensors, estimator or Q. This is not the selected portable architecture, which now integrates steering ESC through controlador.m.

---

<a id="section-5"></a>

> Historical protocol from the clean source snapshot `f6297ceb581373dfe2cbe942dca34fd9cf5a44ac`. Folder names and commands below refer to that restored snapshot. Use the [validation index](Validation.md#section-1) for the current layout.

## Retained moose-style test 02 scenario

[← Current package](../../Current%20State/README.md) · [Saved result and limitations](../../Results/Controllers/Moose_Test_02/README.md)

```matlab

cd(fullfile('PROJECT','Current State','Ensayos_alce_seguimiento'))

run('Ejecutar_alce_seguimiento.m')

% Run the entire MATLAB script to simulate and render only Alce_PP_02.

```

The `.m` entry point is equivalent. MATLAB R2026a was used. The scenario calls the current Pure Pursuit, longitudinal, ABS/TC and dynamic functions without changing their interiors. Sensors, estimator and ESC are bypassed. Only test 02 remains; rerunning does not recreate discarded campaigns.

Outputs go to `PROJECT/Results/Moose_Test_02` and overwrite only this retained scenario's evidence. The published copy replaces workstation-specific paths with paths derived from the script location. Recorded data are unchanged. `validar_alce_seguimiento` resolves historical plant/control source paths locally; it excludes `configuracionIntegracion.m` from historical hash comparison because Q was restored after recording and is not used by this manoeuvre.

The fixed target is 20 m/s; actual speed is governed by forces, tyre limits and TC. It is not clamped. See the results page for the failure, no-braking policy and termination condition.
