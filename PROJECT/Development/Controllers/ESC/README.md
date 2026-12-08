<a id="section-1"></a>

# ESC development

[Overview](#section-1) · [Selective braking](#section-2) · [Steering research](#section-3) · [Steering implementation](#section-4)

[Controllers](../README.md#section-1) · [Selected source](../../../Current%20State/controlESC.m) · [Coordinator](../../../Current%20State/controlador.m)

The progression is selective-braking ESC, improved traction coordination, then steering-priority recovery with selective-braking support. [Selective-braking theory](README.md#section-2), [professional steering-intervention research](README.md#section-3) and the [29 November implementation record](README.md#section-4) preserve the reasoning and sources.

The final selected configuration is speed-dependent ESC V3 at ±3° steering correction, Q sigma [.02 .02 .0001 .01 .01] and R sigma [.85 .85], squared on the diagonal. A 0.30 s approximate predictor updates every 10 ms and prioritizes viable steering candidates. Steering-only intervention retains post-TC motor demand; any selective brake application/release removes all positive motor demand. [Current State](../../../Current%20State/README.md) defines the exact active settings.

## Experimental tractor support V2

[Source and checks](../ESC_V2/README.md) adds a light brake-equivalent subtraction while both rear net forces stay positive. It seeks a small correcting yaw moment to assist steering before net selective braking. The prototype passed sign, bounds, ramp, selector and short plant checks. **It has no validated complete lap and is not selected.**

No abandoned circuit or controller candidate is silently substituted into the selected state. Each retained result identifies its own configuration.


## Current selected stability supervisor

The selected [controlESC.m](../../../Current%20State/controlESC.m) consumes the estimated motion, nominal steering, post-TC wheel requests and known route. It returns corrected steering, nonnegative selective-brake magnitudes, memory and diagnostics. The coordinator converts those magnitudes into net wheel requests and applies ABS afterwards; achieved yaw moment is not assumed equal to requested yaw moment.

The reference yaw rate comes from a small-angle bicycle relation, bounded by nominal adhesion:

$$r_{ref,raw}=\frac{\bar v_x\delta_{nom}}{L+K_u\bar v_x^2},\qquad
K_u=\frac{m}{L}\left(\frac{l_t}{C_{ad}}-\frac{l_d}{C_{at}}\right),\qquad
|r_{ref,raw}|\leq\frac{0.85\min(\mu_i)g}{\max(\bar v_x,2)}.$$

The implementation filters longitudinal/lateral velocity components and the reference with 80 ms time constants, and measured yaw rate with 30 ms. It compares sideslip to a bounded steady-state bicycle sideslip reference rather than insisting that beta be zero in a curve. Its filtered speed gate is 2 m/s. Below 30 km/h hysteresis activates for yaw error above 0.15 rad/s or sideslip-reference error above 5°, and releases when both fall below 0.06 rad/s and 2°. V3 multiplies all four thresholds by a continuous speed factor: 1 up to 30 km/h, 0.1 + 0.9*((120-v_kmh)/90)^2 from 30 to 120 km/h, and 0.1 above 120 km/h. The ±3° steering correction bound is unchanged.

When needed, seven steering-correction candidates spanning ±3°, plus the current correction when distinct, are evaluated every 10 ms over a 0.30 s approximate prediction. Viable candidates take precedence over lower-cost nonviable candidates. The correction has 50 ms smoothing and a 1.5 rad/s rate limit; the total equivalent angle is still clipped to ±0.5 rad. Predictor equations, feasibility thresholds and research precedents are retained in the implementation/research sections below. The predictor assumes locally fixed forward speed and nominal capacities; it is not a complete plant rollout or a formal guarantee of recovery.

If the selected candidate is not viable and the residual requested moment exceeds 30 Nm, selective braking supports steering. The residual subtracts the predictor's approximate steering-generated moment from the requested yaw correction. For braking magnitude B at wheel i, its wheel-angle-dependent lever arm is

$$\ell_i=y_i\cos\delta_i-x_i\sin\delta_i,\qquad M_{brake,i}=\ell_i B_i.$$

The implementation selects a wheel with the appropriate moment sign, using front candidates for the oversteer/large-sideslip branch and rear candidates otherwise; it prefers the larger effective lever arm and caps the requested braking magnitude at 1800 N. This is the project's selection policy, not a proprietary production ESC law. ABS, saturation and simultaneous tractive demands can reduce or alter the resulting moment.

Steering-only action does not cut traction. While any ESC brake remains applied, including release, the final coordinator removes positive motor demand from both rear wheels regardless of which wheel is braked. The earlier wheel-local/50% policy remains a historical implementation. Emergency priority is handled outside this ESC. Experimental tractor-support V2 remains a separate block-verified candidate, not the selected supervisor.

Final full-loop evidence uses the selected V3 Q/R and completes 14 corners in 47.530 s with 0.489 m maximum CG error and no CG departures. The 47.168 s reduced-Q/R=1 result is historical. The original-Q steering trials recorded below are different experiments. Their reported success or failure must not be interpreted as a run of today's selected covariance setting. A completed lap and low CG path error still do not establish full-body clearance or robust recovery in every manoeuvre.

---

<a id="section-2"></a>

## ESC V1: theory, implementation and scope

[Runnable scenario](../Validation.md#section-4) · [Recorded evidence](../../../Results/Controllers/ESC_V1_13m/README.md)

### Control objective and reference

ESC V1 requests a corrective yaw moment through wheel braking. Pure Pursuit remains the source of steering; this ESC does not add active steering. Propulsion is removed while braking or its release is active, matching the hybrid plant's prohibition on simultaneous positive and negative wheel-force commands.

The reference uses a steady-state linear bicycle relation, with `Cf` and `Cr` denoting total axle cornering stiffnesses:

```math

K_u=\frac{m}{L}\left(\frac{b}{C_f}-\frac{a}{C_r}\right),\qquad

r_0=\frac{v_x\delta}{L+K_uv_x^2}.

```

The reference is limited to `0.85 min(mu) g / max(vx,2)` and filtered with an 80 ms time constant. Here `delta` is the equivalent road-wheel angle, not an unconverted steering-wheel angle. The controlled error is `er = rref − r`; vehicle sideslip is `beta = atan2(vy,max(vx,0.1))`.

### Activation and moment demand

Entry occurs when `|er| > 0.15 rad/s` or `|beta| > 5°`. Release requires both `|er| < 0.06 rad/s` and `|beta| < 2°`. Activation is disabled below 2 m/s. During intervention:

```math

M_{z,req}=1800\,e_r+2500\,\beta,

\qquad |M_{z,req}|\leq1000\ \mathrm{Nm}.

```

The sideslip sign follows the package's X-forward/Y-left convention. These gains and thresholds are initial simulation choices, not identified Bosch calibration or guarantees for another vehicle.

### Wheel selection and actuation

Front-wheel candidates are used for same-direction oversteer or excessive sideslip; rear-wheel candidates otherwise. Selection checks the sign and magnitude of the direct braking moment arm:

```math

\ell_i=y_i\cos\delta_i-x_i\sin\delta_i,\qquad

\Delta M_{z,i}=b_i\ell_i,\quad b_i\geq0.

```

The largest valid lever arm determines the selected wheel; requested braking is limited to 1800 N. Application/release time constants are 15/20 ms, followed by the existing modulated force-based ABS. The selection is a simple heuristic, not an optimal allocation. Changed lateral tyre force also contributes to the actual yaw response, so the direct moment expression alone does not predict the whole vehicle response.

There is no path-curvature speed planner or common preventive deceleration request in this controller. Its reference speed remains 20 m/s; actual speed decreases as an outcome of stabilization. The driver sends no negative wheel-force demand. The original physical model and ABS/TC blocks remain intact.

### Relationship to real ESC

Bosch describes comparison of desired and actual motion followed by powertrain/brake intervention. Its technical teaching material separates reference generation, yaw-moment regulation and wheel-level allocation. Vehicle sideslip estimation is important when yaw rate alone does not describe stability. These principles motivate the structure, not its numerical calibration. [Bosch ESP overview](https://www.bosch-mobility.com/en/solutions/braking-systems/electronic-stability-program/), [Bosch technical lecture, pp.24–43](https://moodle.hs-kempten.de/pluginfile.php/41757/mod_resource/content/1/02_Bremsbasierte-Assistenzsysteme_ESP_HSK_WSS21-22.pdf), [van Zanten, public SAE abstract](https://saemobilus.sae.org/papers/bosch-esp-systems-5-years-experience-2000-01-1633).

### Current evidence and next integration work

In the 13 m-transition test, maximum sideslip falls from 87.8843° to 1.8809°. The baseline aborts at 3.810 s; the controlled car completes at 7.052 s, with three cone contacts. Stabilization is demonstrated in this case; cone-clearance success is not.

The moose benchmark supplies perfect state and physical capacity memories explicitly. The later [33-corner complete-loop harness](../Validation.md#section-2) now supplies estimated motion and controller-owned capacity prediction, combining nominal and selective braking before one final ABS call. It completes in 191.074 s versus 190.006 s with perfect state. The default fourteen-corner entry remains separate; multiple noise seeds and targeted validation are still needed. No active steering or hydraulic pressure plant has been added. The 3D recording is a visualization of the same planar histories, not an additional dynamic simulation.

---

<a id="section-3"></a>

## Decision record: steering intervention for stability control

Recorded: 29 November 2026. Status: research and proposed design direction; not implemented or validated. Publication: retain locally for a later GitHub README/documentation update.

### Project decision and scope

The intended priority is to attempt vehicle stabilization through corrective front steering, using selective wheel braking when steering authority is insufficient. This is a project design choice supported by related experimental and production examples; it is not claimed to reproduce a proprietary Bosch, Lexus or other manufacturer algorithm.

The immediate research question is **when to intervene in steering**, rather than the final steering feedback law. Pure Pursuit remains the nominal path-following controller. A proposed supervisory stabilizer would modify its demand when necessary for stability. No controller, estimator, sensor, plant or Q configuration was changed by this research.

### Sources and their decision relevance

#### 1. Stanford: shared control with safe driving envelopes

- Author: Stephen Erlien.

- Title: *Shared Vehicle Control Using Safe Driving Envelopes for Obstacle Avoidance and Stability*.

- Date: March 2015.

- Primary source: https://ddl.stanford.edu/publications/thesis/shared-vehicle-control-using-safe-driving-envelopes-obstacle-avoidance-and

- Evidence: the thesis describes predictive assessment of whether nominal driver commands permit a safe trajectory within handling and environmental envelopes. Intervention seeks to preserve nominal commands whenever feasible. The approach was experimentally evaluated with human drivers on a vehicle in low-friction conditions.

- Decision relevance: use predicted feasibility, rather than path error alone, to decide when nominal steering needs intervention. Consider both stability and available road space.

- Limit: this shared-control architecture does not establish our future controller gains or prove that a strict steering-first policy is optimal in every manoeuvre.

#### 2. Stanford: autonomous path tracking with stability and environmental constraints

- Authors: Matthew Brown, Joseph Funke, Stephen Erlien and J. Christian Gerdes.

- Title: *Safe Driving Envelopes for Path Tracking in Autonomous Vehicles*.

- Publication: *Control Engineering Practice*, 2016; author-hosted preprint dated 20 April 2016.

- Primary source PDF: https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/brown_safe_driving_envelopes_2016_0.pdf

- Publication page: https://ddl.stanford.edu/publications/journal/safe-driving-envelopes-path-tracking-autonomous-vehicles

- Relevant passages: abstract and introduction; vehicle/tyre model and safe-envelope formulation.

- Evidence: MPC combines desired-path tracking with stability and obstacle-avoidance envelopes, allowing limited deviations from the nominal path to avoid loss of control or collision. The controller was implemented on an experimental vehicle.

- Decision relevance: stabilizing yaw alone is insufficient if the recovery leaves the road. A steering correction must be assessed against tyre authority and environmental boundaries as well as trajectory objectives.

- Limit: an experimental controller with its own models and assumptions is not validation of our current four-wheel model or original-Q estimator.

#### 3. Lexus: production VDIM and active steering

- Organization: Lexus UK.

- Title: *The New Lexus GS 450h*, first-generation UK launch press pack, May 2006.

- Primary source PDF: https://media.lexus.co.uk/wp-content/uploads/sites/3/pdf/GS-450h-1st-gen-press-pack.pdf

- Relevant location: VDIM discussion, PDF pages 26–29, particularly the oversteer and understeer examples.

- Evidence: the documented oversteer strategy introduces a countersteer correction through VGRS at the onset of oversteer, then commands braking and hybrid torque control if oversteer persists. The document also describes restricting excessive steering to retain front-wheel grip in understeer.

- Decision relevance: a production precedent exists for early corrective steering supported by braking/powertrain actions. More steering is not always the appropriate response to understeer.

- Limit: this is a driver-assistance/stability system, not an autonomous path tracker. The sequence described for oversteer is not a universal direction-first rule for all operating conditions. Public press material does not disclose the complete trigger logic, gains or calibration. Do not adopt the document's stated steering authority as a calibrated value for our vehicle.

#### 4. Autoware: practical autonomous steering control

- Organization: Autoware Foundation.

- Title: *MPC Lateral Controller*, Autoware Universe documentation.

- Primary source: https://autowarefoundation.github.io/autoware_universe/latest/control/autoware_mpc_lateral_controller/

- Documentation consulted: 29 November 2026. The `latest` page can change.

- Relevant sections: Design, Filtering, Vehicle Model, Lowpass Filter for Noise Reduction, and How to tune MPC parameters.

- Evidence: the controller generates steering angle/rate commands, considers steering delay and dynamics, filters feedback/output signals, and supports steering-rate limits dependent on velocity and curvature. The documentation warns about degraded performance from inaccurate input signals.

- Decision relevance: intervention and release should account for actuator limits, delay, noise and reliable state feedback. Avoid directly converting a fluctuating estimated state into abrupt steering commands.

- Limit: this is primarily path-tracking documentation, not evidence that this controller implements our proposed ESC supervisor. Default filter or actuator parameters are not transferable calibrations.

#### 5. Bosch: coordinated motion control

- Organization: Bosch Mobility.

- Title: *Vehicle Motion Management*.

- Primary source: https://www.bosch-mobility.com/en/solutions/software/vehicle-motion-management/

- Evidence: Bosch describes integrated control of braking, steering, powertrain and suspension, with anticipatory vehicle-dynamics functions.

- Decision relevance: coordinate actuator requests through a common supervisor rather than adding mutually conflicting steering and brake corrections.

- Limit: the public overview does not disclose a steering intervention threshold, an explicit steering-first hierarchy, or a reproducible control law. It cannot support a claim that our proposed hierarchy is Bosch's implementation.

### Implications for a future policy — not yet implemented

1. Distinguish nominal path tracking from stability intervention.

2. Assess yaw-rate error, sideslip and its evolution, rear-axle slip, front lateral authority, available road space, and steering angle/rate limits. These are candidate project signals, not a universal manufacturer sensor list.

3. Prefer minimum necessary correction when the nominal demand predicts unsafe motion.

4. Give steering priority when an admissible steering action can maintain or restore a safe evolution.

5. Escalate to selective braking when steering cannot achieve that result within tyre, actuator and environmental constraints. Priority should not mean waiting an arbitrary interval for an actual failed recovery.

6. Address noisy state estimates through an explicit intervention/release design. Thresholds, persistence, hysteresis, uncertainty handling and prediction horizon remain to be designed and tested; no numerical calibration is justified by these sources alone.

7. Preserve a nominal reference independent of the corrective steering action so that the stabilizer does not redefine its own target through its intervention. This is a project architecture consideration requiring validation.

### Claims to avoid in the future README

- Do not present all steering control as stability control: autonomous path tracking and active stabilization have different objectives.

- Do not describe the production Lexus example as an autonomous-driving experiment.

- Do not claim that Bosch or all manufacturers prioritize steering before braking in every situation.

- Do not claim that steering can recover any state, create additional adhesion, or compensate for arbitrarily poor state estimation.

- Do not describe the future policy as implemented, calibrated or validated until separate tests establish those results.

### Draft README paragraph

> We are investigating a stability supervisor that corrects the nominal Pure Pursuit steering demand before requesting additional selective braking when steering authority is insufficient. The intervention concept is informed by Stanford's experimentally evaluated safe-driving-envelope controllers and the production Lexus VDIM example of early countersteering supported by braking and powertrain control. Autonomous steering documentation from Autoware motivates explicit treatment of actuator delay, steering-rate limits and noisy feedback. This is a proposed project policy, not a reproduction of a proprietary production controller; its trigger logic, arbitration and calibration remain to be validated.

Use the numbered primary-source links above beside the corresponding claims when incorporating this paragraph into repository documentation.

---

<a id="section-4"></a>

> Historical 29 November original-Q trial record. The 30 November selected configuration is documented in [Current State](../../../Current%20State/README.md).

## Experimental ESC V1: steering priority with selective-braking support

Recorded: 29 November 2026. Status: initial experimental implementation; not selected as the global ESC. The prior selected controller, plant, sensors and estimator are preserved.

### Implementation

Pure Pursuit supplies nominal steering. A filtered nominal yaw reference is limited by nominal adhesion. A linear-bicycle steady-state sideslip reference is used rather than demanding zero sideslip in every corner. The supervisor activates for yaw error above 0.15 rad/s or sideslip-reference error above 5 degrees; it releases below 0.06 rad/s and 2 degrees, with a 2 m/s lower operating threshold.

Every 10 ms an approximate saturated bicycle predictor evaluates seven correction angles plus the previous correction, over 0.30 s with 20 ms integration. Predicted steering correction dynamics are included. A direction candidate satisfying the predictor's checks has priority over every candidate that fails them, irrespective of nominal tracking cost. If none passes, the controller chooses the lowest-cost candidate and requests selective braking for the moment remaining after its estimated steering contribution. ABS is the final braking stage; TC remains enabled. Opposite-rear traction retains the previously tested 50% fraction during rear ESC braking.

Internal correction has a 50 ms first-order response and a 1.5 rad/s rate bound. Total steering is clipped to ±0.5 rad. Final clipping against nominal Pure Pursuit demand can change the effective added correction more quickly than the internal ramp; it is not a total steering-actuator rate model.

The predictor uses estimated state and controller-owned capacity, nominal tyre coefficients and known circuit geometry. It never receives the true vehicle state. It assumes constant longitudinal speed over its short horizon and approximates the road locally. It is a finite-candidate supervisor, not a full MPC optimizer or a formal reachability proof. Finite candidate infeasibility does not establish that no physically feasible steering trajectory exists.

Initial feasibility checks: predicted lateral position within ±1.25 m of the local nominal centre, sideslip-reference error below 10 degrees along the horizon, terminal yaw error below 0.25 rad/s, terminal sideslip-reference error below 7 degrees, and terminal rear slip angle below 10 degrees. These are initial project calibration assumptions, not manufacturer-derived settings. No explicit covariance-based confidence weighting or online adhesion identification is included yet.

### Test configuration

14-corner circuit, complete sensor/EKF loop, ABS/TC/ESC enabled. Each case runs one lap. All use `Q=diag([0.02 0.02 0.005 0.10 0.10].^2)` and the unchanged sensor noise, R, P0, driver, speed planner and physical model. Q is overridden only inside these trial runners. The paired seed-1 reference is the previous brake-only ESC with opposite-rear traction at 50%: 92.910 s and 1.248 m maximum lateral path error.

| Correction limit | Noise seed | Lap [s] | Maximum lateral error [m] | CG outside corridor [%] | ESC braking [s] |

|---|---:|---:|---:|---:|---:|

| 3° | 1 | 59.848 | 1.037 | 0.000 | 45.468 |

| 6° | 1 | 56.794 | 2.436 | 2.715 | 41.104 |

| 3° | 2 | 60.760 | 0.980 | 0.000 | 45.922 |

| 3° | 3 | 59.876 | 1.092 | 0.000 | 47.144 |

Completing a lap does not establish absence of cone contact. Corridor departures are measured using the centre of gravity, not the whole body. Reference comparisons change the supervisory ESC architecture, including filtering, sideslip reference and brake arbitration; time differences cannot be attributed to steering alone. Multiple seeds expose sensitivity but do not constitute comprehensive robustness validation.

### Reproduction and sources

The historical local runners were named `Ejecutar_pruebas_ESC_direccion_V1` and `Ejecutar_14_curvas_Q_original_ESC.m`. They are not standalone files in this merged documentation folder. The [original-Q recording and metrics](../../../Results/Controllers/ESC_Steering_V1_14/README.md) retain the actual trial settings; public reproduction tools identify the specific source/configuration they restore.

The design precedents and their limits are retained in the [research section of this same page](#section-3), including:

- Stanford shared-control envelopes: https://ddl.stanford.edu/publications/thesis/shared-vehicle-control-using-safe-driving-envelopes-obstacle-avoidance-and

- Brown et al., 2016: https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/brown_safe_driving_envelopes_2016_0.pdf

- Lexus production VDIM example: https://media.lexus.co.uk/wp-content/uploads/sites/3/pdf/GS-450h-1st-gen-press-pack.pdf

- Autoware steering controller design: https://autowarefoundation.github.io/autoware_universe/latest/control/autoware_mpc_lateral_controller/

This experiment is not claimed to reproduce any proprietary production algorithm. These were the implementation-record assumptions at the time. The trial recordings are now published as official gallery evidence with their original configurations; publication is no longer pending.

## ESC V3: speed-dependent activation, 6 December

The 33-corner investigations distinguished estimator tuning, actuator coordination and activation sensitivity. The portable refactor was audited against its pre-portable source: the steering ESC, ABS/TC, sensing/estimation and coordination logic match after renaming/local helper consolidation. A replay of 6,026 saved control samples gave zero difference. The old successful November 33-corner run used an earlier brake-only/global-traction-cut policy; it is not the same controller configuration as the later steering-priority reference.

Selective braking was not disabled in the failed later trial: over 12.05 s it requested braking for 5.010 s and transmitted a negative tyre force for 5.002 s while the driver still requested acceleration. A representative 1,464 N ESC request became 1,017 N after ABS and only 347 N transmitted at the tyre. Requested yaw moment is therefore not guaranteed realized moment. Cutting positive motor demand during any selective brake application/release extended progress from 4.99% to 97.48% with the then-mistaken `.08` position Q terms. That policy was implemented in a separate experimental coordinator, not silently installed as Current State.

The corrected-Q study subsequently held `[.02 .02 psi .01 .01]` and R sigma `.85`. With motor cut, three psi settings completed; psi `.00001` remained CG-contained. For a matched comparison we retained psi `.0001`, where fixed-threshold control completed with excursions, and changed only activation/hysteresis in V3.

### Threshold law and scope

Let `v` be filtered estimated longitudinal speed in km/h. Define:

```text
c(v) = 1                                      for v <= 30
c(v) = 0.1 + 0.9 * ((120 - v) / 90)^2          for 30 < v < 120
c(v) = 0.1                                    for v >= 120
```

Entry uses `abs(r_ref-r) > 0.15*c(v)` rad/s **or** `abs(beta-beta_ref) > 5*c(v)` degrees, above the existing 2 m/s minimum speed. Release requires both errors below `0.06*c(v)` rad/s and `2*c(v)` degrees. Scaling release thresholds preserves the original hysteresis ratios. The law is continuous, with a slope change at 30 km/h. It is an initial project calibration, not a Bosch parameter set.

The ±3° steering correction, filters, 0.30 s predictor, candidate scoring and feasibility bounds remain unchanged. Braking still requires an active ESC, no viable steering candidate and residual requested moment above 30 N·m. This is **earlier overall ESC activation**, not a direct rule that brakes at a speed-dependent steering angle. The earlier proposed ±3° to ±0.3° steering-amplitude parabola was not implemented; the user clarified that activation thresholds were the intended variable.

| Speed [km/h] | Yaw-rate entry [rad/s] | Sideslip-error entry [degrees] |
|---|---:|---:|
| <=30 | .150 | 5.0 |
| 60 | .075 | 2.5 |
| 90 | .030 | 1.0 |
| >=120 | .015 | .5 |

Bosch describes ESP comparing actual and desired motion, reducing engine power and braking individual wheels when needed: [Bosch Mobility ESP operation](https://www.bosch-mobility.com/en/solutions/braking-systems/electronic-stability-program/). This supports the coordination rationale, not the numerical thresholds or the prototype's steering-first predictor. Earlier intervention can also increase sensitivity to measurement errors; hysteresis, filtered inputs and further seed/manoeuvre tests remain necessary.

### Implementation and evidence

- [controlESC_V3.m](controlESC_V3.m): standalone experimental ESC with dynamic entry/release thresholds and local helpers.
- [controlador_motor_cut.m](controlador_motor_cut.m): experimental coordinator, removing positive motor-force requests during selective braking/release while retaining negative driver demands and one final ABS stage.
- [Matched 33-corner results, histories and videos](../../../Results/Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md): 207.552 to 198.912 s, maximum CG error 6.186 to 1.494 m, CG departures 1.241% to zero, seed 1.
- [Covariance studies](../../../Results/Supporting%20Systems/Covariance_33_2026_12_06/README.md): unsuccessful and successful settings, with the `.08` to `.02` input correction recorded explicitly.

V3 is verified at the transition speeds and in activation/hysteresis checks. Replaying its first 30 s from recorded measurements reproduces saved forces, steering and estimates exactly. These software/evidence checks do not prove global stability, cone clearance or experimental validity. More active control and a faster lap in one scenario do not alone establish general superiority. V2 continues to identify the separate earlier tractor-support experiment; V3 is the speed-threshold implementation documented here.

## Selected V3 reference — 8 December 2026

The user selected V3 speed-dependent activation together with the last successful V3 full-loop calibration: Q sigma `[.02 .02 .0001 .01 .01]`, R sigma `[.85 .85]`, both squared on the diagonal. The positive motor-demand cut during any selective brake application/release is part of this selection. The ±3-degree steering amplitude, steering-first predictor and residual-moment braking gate remain unchanged. V2 tractor support is not selected.

The defaults are promoted into [Current State](../../../Current%20State/README.md), while the former portable package is retained in Git and local history. Neither the dynamics nor the sensing/estimator internals are retuned by this promotion. The later ice tests bypassed sensors/estimation and therefore did not choose a different Q/R. [Selection verification with the latest plant](../../../Results/Complete%20Loop/Selection_V3_2026_12_08/README.md).
