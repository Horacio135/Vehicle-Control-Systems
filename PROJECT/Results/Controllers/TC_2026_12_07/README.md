# TC direct-state tests — 7 December 2026

[Play the two recordings](https://horacio135.github.io/Vehicle-Control-Systems/#tc-tests). Orange is TC off and blue TC on. The physical block and TC are unchanged during these trials; ABS, ESC, sensors and estimator are excluded. Both driven rear wheels receive equal requests after the existing 0.98 capacity limiter, using the lower rear-wheel limit for both as in the coordinator.

## Tight-turn acceleration

[Video](TC_radio6_2D_x1.mp4) · [Metrics](Curve_Metrics.json). A common initial phase maintains approximately 2 m/s over 4 m, with steering introduced before acceleration. At 4.0037 m and 2.006 s, both branches start from exactly the same state and request 5000 N with a 10 ms rise for 3 s. Steering remains at 14.306 degrees equivalent to a geometric radius of 6 m; Ackermann is applied within the plant. No path follower forces the trajectory to that radius. The TC-on case reaches 12.036 m/s; the unregulated case loses stability and ends at 1.410 m/s. Extreme-spin slip values depend on low-speed denominator regularization and the nonnegative longitudinal-speed clamp; they are not experimentally validated tyre behaviour.

## Standing start

[Video](TC_arranque_2D_x1.mp4) · [Metrics](Bench_Metrics.json). Both cases start from rest with straight steering and the same 5000 N request, introduced with a 10 ms rise for 5 s. Time to 10 m/s is 2.640 s without TC and 1.288 s with TC. Final speeds are 25.963 and 32.428 m/s respectively. These are configuration-specific numerical results.

The MP4 files were rendered directly with MATLAB VideoWriter at 20 fps and normal simulation speed from the saved numerical histories, without resimulation. Both include actual body/wheel orientation, close views and synchronized speed, slip and transmitted-force traces. [Media verification](Media_Verification.json) records frame counts, dimensions and hashes. The light telemetry traces show the complete reference history; bold traces indicate the current playback time.
