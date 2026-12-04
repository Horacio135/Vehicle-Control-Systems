# Steering ESC without sensors or estimator

**Official gallery recording; the original direct-state configuration is retained.** [Watch the video](https://horacio135.github.io/Vehicle-Control-Systems/#esc-direct-state) · [MP4](ESC_steering_direct_state_14corners_2D_x1.mp4) · [Metrics](Metrics.csv)

The saved 14-corner run removes both the sensor and state-estimator block calls. The same experimental steering-priority ESC V1 (±3°), ABS, TC, physical model, track, speed planner, driver and initialization are retained. Controller inputs receive the true physical motion state. Existing ESC filters and controller-owned tyre-capacity prediction are retained; internal true tyre memories are not supplied as measurements. Q is not used because the EKF is not executed. This is a separate diagnostic test, not a change to the selected sensing/estimation configuration.

| Metric | Sensors and EKF, seed 1 | Direct true state |

|---|---:|---:|

| Lap time [s] | 59.848 | 47.112 |

| Maximum lateral CG error [m] | 1.037 | 0.313 |

| ESC steering correction [s] | 51.752 | 2.844 |

| ESC selective braking [s] | 45.468 | 0.410 |

| CG outside corridor [%] | 0 | 0 |

ESC therefore still intervenes with direct true-state feedback: steering correction for 6.04% and selective braking for 0.87% of the lap. This simultaneous removal of sensing and estimation does not isolate the independent contribution of measurement noise versus estimator behaviour. Centre-of-gravity containment is not a body-clearance or cone-contact validation. Results are simulation evidence, not experimental validation.

The 2D video replays the saved data at normal speed, 20 fps. There is no estimated outline because no state estimator runs. The lower graph shows Pure Pursuit nominal steering, final steering and ESC correction. Wheel colours indicate requested braking/traction, not guaranteed transmitted force. No physics simulation was repeated for rendering.

![Comparison with the estimated loop](Comparison.png)
