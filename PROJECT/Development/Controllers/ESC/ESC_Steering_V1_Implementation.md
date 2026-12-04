> Historical 29 November original-Q trial record. The 30 November selected configuration is documented in [Current State](../../../Current%20State/README.md).

# Experimental ESC V1: steering priority with selective-braking support

Recorded: 29 November 2026. Status: initial experimental implementation; not selected as the global ESC. The prior selected controller, plant, sensors and estimator are preserved.

## Implementation

Pure Pursuit supplies nominal steering. A filtered nominal yaw reference is limited by nominal adhesion. A linear-bicycle steady-state sideslip reference is used rather than demanding zero sideslip in every corner. The supervisor activates for yaw error above 0.15 rad/s or sideslip-reference error above 5 degrees; it releases below 0.06 rad/s and 2 degrees, with a 2 m/s lower operating threshold.

Every 10 ms an approximate saturated bicycle predictor evaluates seven correction angles plus the previous correction, over 0.30 s with 20 ms integration. Predicted steering correction dynamics are included. A direction candidate satisfying the predictor's checks has priority over every candidate that fails them, irrespective of nominal tracking cost. If none passes, the controller chooses the lowest-cost candidate and requests selective braking for the moment remaining after its estimated steering contribution. ABS is the final braking stage; TC remains enabled. Opposite-rear traction retains the previously tested 50% fraction during rear ESC braking.

Internal correction has a 50 ms first-order response and a 1.5 rad/s rate bound. Total steering is clipped to ±0.5 rad. Final clipping against nominal Pure Pursuit demand can change the effective added correction more quickly than the internal ramp; it is not a total steering-actuator rate model.

The predictor uses estimated state and controller-owned capacity, nominal tyre coefficients and known circuit geometry. It never receives the true vehicle state. It assumes constant longitudinal speed over its short horizon and approximates the road locally. It is a finite-candidate supervisor, not a full MPC optimizer or a formal reachability proof. Finite candidate infeasibility does not establish that no physically feasible steering trajectory exists.

Initial feasibility checks: predicted lateral position within ±1.25 m of the local nominal centre, sideslip-reference error below 10 degrees along the horizon, terminal yaw error below 0.25 rad/s, terminal sideslip-reference error below 7 degrees, and terminal rear slip angle below 10 degrees. These are initial project calibration assumptions, not manufacturer-derived settings. No explicit covariance-based confidence weighting or online adhesion identification is included yet.

## Test configuration

14-corner circuit, complete sensor/EKF loop, ABS/TC/ESC enabled. Each case runs one lap. All use `Q=diag([0.02 0.02 0.005 0.10 0.10].^2)` and the unchanged sensor noise, R, P0, driver, speed planner and physical model. Q is overridden only inside these trial runners. The paired seed-1 reference is the previous brake-only ESC with opposite-rear traction at 50%: 92.910 s and 1.248 m maximum lateral path error.

| Correction limit | Noise seed | Lap [s] | Maximum lateral error [m] | CG outside corridor [%] | ESC braking [s] |
|---|---:|---:|---:|---:|---:|
| 3° | 1 | 59.848 | 1.037 | 0.000 | 45.468 |
| 6° | 1 | 56.794 | 2.436 | 2.715 | 41.104 |
| 3° | 2 | 60.760 | 0.980 | 0.000 | 45.922 |
| 3° | 3 | 59.876 | 1.092 | 0.000 | 47.144 |

Completing a lap does not establish absence of cone contact. Corridor departures are measured using the centre of gravity, not the whole body. Reference comparisons change the supervisory ESC architecture, including filtering, sideslip reference and brake arbitration; time differences cannot be attributed to steering alone. Multiple seeds expose sensitivity but do not constitute comprehensive robustness validation.

## Reproduction and sources

Run `Ejecutar_pruebas_ESC_direccion_V1` from this experiment folder, or run `Ejecutar_14_curvas_Q_original_ESC.m` inside an individual case. The combined runner copies freshly generated results to the common results folder.

Design precedents and their limits are recorded separately in `Documentacion/Toma_de_decisiones/ESC_Steering_Intervention_Research.md`:

- Stanford shared-control envelopes: https://ddl.stanford.edu/publications/thesis/shared-vehicle-control-using-safe-driving-envelopes-obstacle-avoidance-and
- Brown et al., 2016: https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/brown_safe_driving_envelopes_2016_0.pdf
- Lexus production VDIM example: https://media.lexus.co.uk/wp-content/uploads/sites/3/pdf/GS-450h-1st-gen-press-pack.pdf
- Autoware steering controller design: https://autowarefoundation.github.io/autoware_universe/latest/control/autoware_mpc_lateral_controller/

This experiment is not claimed to reproduce any proprietary production algorithm. Publication to GitHub and video rendering are pending a separate request.
