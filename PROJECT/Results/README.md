# Simulation results

**29 November — [ESC opposite-rear traction comparison](ESC_Rear_Traction_Comparison/README.md):** synchronized 100% / 50% / 25% original-Q runs, with sensing, estimation, ABS, TC and ESC. Laps: 61.278 / 92.910 / 99.100 s. This diagnostic comparison does not replace the selected operating configuration.

**Latest official result — 28 November:** [33-corner complete loop](Extreme_33_Corners/README.md) with sensors, EKF, ABS, TC and ESC: 191.074 s lap, 0.505 m maximum actual path error and 0.154 m position-estimation RMSE. The perfect-state reference takes 190.006 s. The campaign also retains the four-case aid test, whole-track recovery comparison and explicitly perfect-state telemetry videos.

**Separate manoeuvre benchmark — 28 November:** [ESC V1 with 13 m transitions](ESC_V1_13m/README.md), including the approved normal-speed 3D comparison, full histories and cone-contact verification. Maximum sideslip is 87.88° without ESC and 1.88° with ESC; the controlled run completes but contacts three cones.

[← Project](../README.md) · [Current loop and videos](Modulated_ABS/README.md) · [Historical videos](Hybrid_Tests/README.md) · [Numerical archive](Numerical/README.md)

**Recorded evidence, including failed attempts and degraded behaviour.** Each campaign retains its model/configuration. The latest estimated-loop videos are 2D; earlier 3D videos use older dynamics/control configurations.

## Saved complete loop with previous reduced Q

| Case | Lap time [s] | Maximum path error [m] | Position-estimator RMSE [m] |
|---|---:|---:|---:|
| Estimated loop with ABS/TC | 47.370 | 0.350 | 0.142 |
| Estimated loop without ABS/TC | 101.228 | 7.258 | 3.145 |
| Perfect-state reference with ABS/TC | 47.132 | 0.329 | — |

See [the complete-loop page](Closed_Loop/README.md) for the normal-speed real/estimated video, synchronized ABS/TC comparison, full histories, first failed attempt and error definitions. The uncontrolled case leaves the corridor. The adjustment changed Q in configuration, not block equations or sensor noise. A [same-measurement replay and departure chronology](../Documentation/Estimator_Q_and_Failure_Analysis.md) distinguish estimator improvement from physical stability.

## Evidence after V12

| Stage | Evidence |
|---|---|
| [Modular integration](Modular_Integration/README.md) | Initial ABS/TC runs, Pure Pursuit adjustment, earlier 2D/3D videos and tyre alternatives |
| [Slip-model audit](Tire_Model_Study/README.md) | Eight ablations, combined-slip diagnosis, curves and chronology |
| [Ackermann](Ackermann/README.md) | Geometry checks and controlled/uncontrolled histories |
| [Sensors](Sensors/README.md) | Noise statistics, GPS scheduling and measurement compatibility |
| [Estimator](Estimator/README.md) | Lateral/direction extension and GPS-outage benchmark |
| [Complete loop](Closed_Loop/README.md) | Current runs, estimation errors and failure analysis |

## Historical V10–V12 comparison at a 35 m/s cap

Same fourteen-corner stress circuit:

| Configuration | Time [s] | Max. error [m] | RMS [m] | CG outside [%] | Lock mode [%] | Saturation [%] |
|---|---:|---:|---:|---:|---:|---:|
| V10 baseline | 51.384 | 1.263 | 0.497 | 0 | 12.276 | 45.429 |
| V11 demanding map | 47.680 | 0.776 | 0.238 | 0 | 19.869 | 78.629 |
| V12 extreme acceleration | 149.036 | 4.347 | 1.258 | 18.103 | 3.225 | 99.361 |

Percentages use time samples: lock mode if any wheel is flagged; saturation if any lambda<1-1e-6; outside if the CG crosses the track boundary. They do not describe the entire body envelope. V12's lower lock percentage does not demonstrate better braking: total duration changes substantially and traction loss dominates.

## V1–V12 evidence by stage

| Stage | Available evidence |
|---|---|
| V1–V2 | Code additions and separately published results in Dynamic Model; no independent metric tables |
| [V3](V3_Friction_Circle/README.md) | Five PNGs: friction circle, skidpad and telemetry |
| [V4](V4_Load_Transfer/README.md) | Nine PNGs: loads, stiffness and saturation |
| [V5](V5_Slip_Tests/README.md) | One figure and three drift/slalom videos |
| V6–V7 | Code additions and separately published results; historical limitations documented |
| [V8](V8_Braking/README.md) | Braking, release and steering under approximate lock |
| [V9](V9_Speed_Planner/README.md) | Speed profiles, forces and tracking response |
| [V10](V10_Stress/README.md) | Stress circuit and abrupt driver demands |
| [V11](V11_Speed_Mapping/README.md) | More demanding mapping versus baseline |
| [V11 3D](V11_3D/README.md) | Single-car chase-camera scene |
| [V12](V12_Aggressive_Acceleration/README.md) | Extreme driving request and degraded tracking |
| [Hybrid videos](Hybrid_Tests/README.md) | Seven MP4s covering V8–V12 |
| [Numerical](Numerical/README.md) | Metrics for 50 histories and temporal CSV data |
| [Run_Sources](Run_Sources/README.md) | Source snapshots for historical configurations |

## What the V1–V12 results support

1. Speed mapping can improve lap time on this circuit without eliminating saturation or approximate locking.
2. Doubling requested drive force does not double transmitted force. V12 shows severe guidance loss and a much slower lap.
3. A 40 m/s cap does not mean the car reaches 40 m/s: V11 records a peak of 37.405 m/s.
4. A 3D display does not validate vertical or wheel-rotation dynamics that are absent.
5. Those historical campaigns are numerical findings from a phenomenological model, not experimental validation or evidence of an implemented ESC or slip-based ABS/TCS.

Current files may differ from the configurations that generated earlier videos. Filenames, configuration JSONs and source snapshots distinguish them. Not every early version has independent numerical records; its stage README states that explicitly.

Original plots and videos retain their recorded labels and filenames. The surrounding documentation, captions and metric definitions are in English.
