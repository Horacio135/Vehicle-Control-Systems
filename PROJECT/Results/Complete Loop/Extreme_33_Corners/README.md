<a id="section-1"></a>

# Extreme 33-corner campaign — 28 November 2026

[Run the scenarios](../../../Development/Controllers/Validation.md#section-2) · [Design decisions and force interpretation](../../../Development/Controllers/Validation.md#section-3) · [Official gallery](https://horacio135.github.io/Vehicle-Control-Systems/#current)

**The complete noisy sensing/EKF loop now includes ABS, TC and ESC V1 and completes this circuit.** The official 2D recording overlays the actual blue car with its estimated orange dotted footprint. This replaces the temporary gallery-access publication; the video bytes are unchanged.

The closed 4,908.2 m circuit has 33 tangent-connected curves, 6 m width, fast linked bends, chicanes, two hairpin modules and long straights. Reference maximum is 40 m/s; the common curvature planner uses 11 m/s² lateral, 6 m/s² acceleration and 12 m/s² braking bounds. Reference speed is not imposed on the physical state. Pure Pursuit uses `Ld=1+0.15*max(vx,0)` in metres.

![Circuit map](Perfect_State__Mapa_circuito.png)

## Same controlled car, perfect versus estimated state

| Metric | Perfect state | Sensors + EKF | Change |

|---|---:|---:|---:|

| Lap time | 190.006 s | 191.074 s | +1.068 s / +0.56% |

| Maximum actual centreline error | 0.430057 m | 0.504636 m | +0.074579 m / +17.34% |

| Effective ABS intervention | 17.312 s | 17.540 s | +0.228 s |

| Effective TC intervention | 114.728 s | 118.030 s | +3.302 s |

| Effective ESC intervention | 20.880 s | 25.042 s | +4.162 s / +19.93% |

| Position-estimation RMSE | Not applicable | 0.153999 m | Euclidean X/Y error |

Both complete. Perfect state is an explicit baseline, not a hidden fallback. The full-loop run also replaces access to true tyre memories with the existing controller-owned capacity prediction. Thus the comparison measures the combined sensing/estimation/interface effect, not sensor noise alone. Intervention durations may overlap; a 19.93% increase in ESC time does not establish an equal increase in force or energy. This is one seed, not a statistical robustness study or a full-body cone-contact audit.

Working `Q=diag([.001 .001 .00001 .003 .003].^2)` is unchanged. GPS sigma is 0.5 m, x/y accelerometer sigma 0.2 m/s², gyro sigma 0.01 rad/s and steering sigma 0.1 degrees. IMU/direction sampling is 2 ms; GPS is every 25 steps. Seed is 1. The first five estimator states start with `P0=eye(5)*1e-3`; the existing internal augmentation is unchanged. No sensor noise was reduced. The capacity calculation needed zero load projections.

## Separate the retained campaigns

| Folder | Evidence and scope |

|---|---|

| [Complete_Loop](README.md#section-2) | Official x1 2D video, complete histories, actual/estimated poses, Q/noise verification |

| [Perfect_State](README.md#section-4) | Four-aid comparison and per-wheel force/capacity evidence; first three cases lose control early |

| [ESC_Recovery](README.md#section-3) | ABS+TC with/without ESC, whole-track view; original aggressive driving resumes after every temporary recovery |

| [Telemetry_Perfect_State](README.md#section-5) | Controlled perfect-state 2D/3D videos with synchronized aid, force, capacity and steering plots |

## Academic interpretation

The model qualitatively reproduces the main adhesion-loss phenomena and the coordinated action of the driving aids. Its results are physically plausible within the adopted assumptions, while quantitative agreement with a particular real vehicle would require parameter identification and experimental validation.

This academic project intentionally defines ABS/TC through requested-versus-available force. Replacing them with production wheel-slip feedback regulators or conducting experimental tyre identification is not a prerequisite for completing that stated scope. The assumptions, tests and limits must remain explicit. Additional noise seeds, targeted aid ablations and emergency scenarios are the appropriate next validation steps.

## Reproducibility records

[Comparison CSV](Perfect_vs_estimated.csv) · [Artifact hashes and unchanged core](../../../Tools/Provenance/Before_Reorganization/extreme_33_artifact_manifest.json) · [MATLAB portability checks](Verificacion_portabilidad.json). The two recorded complete-loop runs use the same physical/control parameters; only sensing, estimation and their input interface differ.

---

<a id="section-2"></a>

## Official 33-corner complete-loop result

[Campaign and perfect-state comparison](README.md#section-1) · [Watch the gallery](https://horacio135.github.io/Vehicle-Control-Systems/#current)

The official [2D recording](Complete_Loop__Full_loop_33_corners_2D_actual_estimated.mp4) includes sensors, the seven-state EKF, estimated-position speed planning, Pure Pursuit, longitudinal control and force-based ABS/TC plus ESC V1. Blue is the actual car; the orange dotted outline uses estimated X, Y and yaw with the same footprint geometry. It is not an uncertainty envelope or a second vehicle.

The lap completes in 191.074 s; maximum actual centreline error is 0.504636 m and Euclidean position-estimation RMSE is 0.153999 m. Effective interventions total 17.540 s ABS, 118.030 s TC and 25.042 s ESC. The video is normal speed, 20 fps; frame quantization makes its duration slightly longer than the physical history.

`Lazo_completo_33_curvas.mat` retains `h`, `p`, `plan`, `pista`, `perfil`, `ayudas` and `resumen`, including actual/estimated states, raw measurements, covariances, orders and wheel forces. `Resumen.json` and `Verificacion_lazo.json` contain numerical summaries and configuration checks. The eighteen core block files are unchanged from the existing package. No obstacles are introduced; emergency intervention is inactive.

The unchanged Q and noise settings are listed in the [campaign page](README.md#section-1). Control never reads physical tyre memories; the existing external capacity model/adapter provides deterministic controller-owned memories from estimates and known previous orders. The state used to initialize the estimator is the declared known initial condition. Subsequent ground truth is used only for sensor synthesis, plant evolution, evaluation and rendering.

This video is the same byte-for-byte recording previously offered as temporary mobile access. It is now official evidence, not an updated physics run. Published labels remain Spanish; repository documentation is English.

---

<a id="section-3"></a>

## Whole-track ESC comparison with temporary driver recovery

[Campaign overview](README.md#section-1) · [Top-down video, x8](ESC_Recovery__Cenital_completa_ABS_TC_con_y_sin_ESC_x8.mp4)

ABS and TC are enabled in both perfect-state cases. Only ESC differs. The orange no-ESC car completes in 806.824 s with 11 recovery episodes and 5,808.05 m travelled; the blue ESC car completes in 190.006 s with none. These are not equivalent-demand lap-performance scores because recovery temporarily changes the driver's actions and the no-ESC car leaves the course repeatedly. Cones are not collision obstacles.

Recovery triggers after 30 m when sideslip exceeds 25 degrees or centreline error exceeds 2.5 m. The driver first requests stopping with neutral steering while total speed exceeds 3 m/s or yaw rate exceeds 0.3 rad/s; it then requests 2 m/s and steers toward the track. Recovery ends after 0.5 s with lateral error below 0.6 m, heading error below 0.2 rad and sideslip below 0.1 rad. **The original aggressive speed profile resumes after every recovery; no persistent prudent-speed cap is retained.** The recovery rule is available in both cases but only the no-ESC case uses it. It uses ordinary steering/longitudinal commands, not an extra selective-braking ESC. Neither pose nor tyre states are reset.

Completion requires the accumulated lap length, centreline error below 1 m and recovery finished. The no-ESC vehicle regains the lane slightly beyond the finish section. Recovery episodes are not necessarily complete high-speed spins. The video keeps the ESC car at its final recorded state while the other continues; its enlarged symbols and heading arrows aid whole-track visibility.

To keep each artifact below GitHub's file-size limit, histories are stored as `Caso_1.mat` and `Caso_2.mat`, and other fields of the original combined MAT are stored in `Contexto_comparacion.mat`. Both histories were checked with `isequaln` against the original combined file. The portable renderer reconstructs the same `historias` cell array; no simulation is rerun or numerical values changed by this split.

---

<a id="section-4"></a>

## Four perfect-state cases

[Campaign overview](README.md#section-1)

All cases share the circuit, profile, initial rest state and driver. Sensors/EKF are bypassed explicitly.

| Aids | End | Time | Progress |

|---|---|---:|---:|

| None | Sideslip exceeds 85 degrees | 11.722 s | 5.873% |

| ABS only | Sideslip exceeds 85 degrees | 11.806 s | 5.930% |

| TC only | Sideslip exceeds 85 degrees | 10.736 s | 6.029% |

| ABS + TC + ESC | Lap completed | 190.006 s | 100.000% |

The three early failures limit isolated-aid comparisons to the first sector. ABS avoids recorded wheel lock in its case but does not prevent lateral instability. TC alone does not stabilize the vehicle. These cases do not isolate every possible aid combination.

`Comparacion_completa.mat` contains the full four histories, configuration, track and profile; individual duplicate case MATs are omitted. `Resumen.csv`, the curve/sector inventories and PNGs complement the [x4 comparison video](Perfect_State__Comparacion_4_coches_2D_x4.mp4). Failed cases are held at their last recorded state and labelled, never restarted or extrapolated. The reported path error concerns the centre, not an audited full-body clearance.

---

<a id="section-5"></a>

## Controlled-car telemetry videos — perfect state

[Campaign overview](README.md#section-1)

The [2D](Telemetry_Perfect_State__ESC_ABS_TC_2D_telemetria_x1.mp4) and [3D](Telemetry_Perfect_State__ESC_ABS_TC_3D_telemetria_x1.mp4) recordings use the same **190.006 s perfect-state controlled history**, not the later 191.074 s sensing/EKF run. Both play at normal speed, 20 fps. The 3D camera follows X/Y with fixed height and orientation; planar physics is not extended to roll, pitch or suspension.

Panels show effective aid intervention (not mere enablement), longitudinal driver demand, summed corrected requests, summed transmitted tyre Fx, effective combined capacity for each wheel and Pure Pursuit's requested angle. Pure Pursuit outputs steering, not a force. Wheel-coordinate Fx sums are not automatically chassis `m*ax`; steering rotation and resistances also matter. Fmax is combined capacity, not remaining longitudinal reserve after lateral use.

Requested force becomes an equivalent motor torque in traction. A 60 kW plant-side power limit and wheel inertia/Pacejka can separate corrected demand from actual contact force. During braking, the friction circle may reduce longitudinal transmission when lateral force is also demanded. These are not an invented plotting time delay; nominal/corrected/actual samples use the saved physical clock. These parameters remain illustrative, not experimentally identified.

Activation traces retain the 2 ms samples. Eight-second panels are precomputed for rendering, then masked to reveal only past data with a synchronized cursor. No future curve is deliberately displayed. Per-wheel nominal/corrected/actual force histories are in `Fuerzas_por_rueda.png`; full-lap intervention history is in `Activacion_y_fuerza_vuelta_completa.png`. `Verificacion_videos.json` records source SHA-256 and MP4 decoding checks. Its source corresponds to `../ESC_Recovery/Caso_2.mat`.
