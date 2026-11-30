# Simulation video gallery

[Watch the gallery](https://horacio135.github.io/Vehicle-Control-Systems/#current).

The first official recording is the **33-corner complete loop with noisy sensors, EKF, ABS, TC and ESC**: 191.074 s lap, 0.505 m maximum actual path error and 0.154 m position estimation RMSE. Blue is the actual vehicle and the orange dotted outline is its estimated pose. This is the same video previously offered for temporary access, now promoted to official evidence. [Scope, data and reproduction](../PROJECT/Results/Complete%20Loop/Extreme_33_Corners/README.md).

There are 18 players: three temporary ESC trials, six current recordings, one diagnostic and eight historical milestones. Additional recordings remain available through archive links. The perfect-state ESC moose test and fourteen-corner ABS comparisons retain their own configurations. The four additional extreme-circuit videos are linked in the archive rather than expanding the compact featured grid; their captions identify perfect-state inputs explicitly.

The selected reference is now the fourteen-corner complete loop with steering-priority ESC V1, reduced Q and R = diag([1 1].^2), with sensors, estimation, ABS and TC enabled. It completes the lap in 47.168 s. [Configuration, evidence and reproduction](../PROJECT/Results/Complete%20Loop/Selected_14_2026_11_30/README.md). This is a validated reference, not a frozen final release; experimental tractor-support ESC V2 is excluded.

Edit `catalog.json` and synchronize the embedded catalogue in `index.html`; run `python gallery/build_gallery.py`. The existing workflow validates and deploys media to GitHub Pages. Videos load only after Play is clicked. Publishing or rendering does not alter any dynamics/controller equations.

## Temporary ESC rear-traction comparison

The synchronized 2D diagnostic compares 100%, 50% and 25% retained drive on the opposite rear wheel during rear-wheel ESC braking, with original Q, sensors, estimation and all aids. Laps take 61.278, 92.910 and 99.100 s. Playback is 4×; the 100% case leaves the corridor. These are diagnostic alternatives, not a definitive replacement for the selected operating configuration. [Results and limitations](../PROJECT/Results/Controllers/ESC_Rear_Traction_Comparison/README.md).

The preceding temporary original-Q video was removed. The traction comparison, estimated-loop steering trial and direct-state steering trial are temporary gallery entries; local simulation evidence is retained.

## Temporary steering-priority ESC V1

The normal-speed ±3° seed-1 video is available in the [temporary steering section](https://horacio135.github.io/Vehicle-Control-Systems/#esc-steering). Q, sensor noise and estimator blocks are retained. The lap takes 59.848 s with 1.037 m maximum path error. [Results and limitations](../PROJECT/Results/Controllers/Temporary_ESC_Steering_V1_14/README.md).

## Temporary direct-state steering ESC

The [normal-speed direct-state recording](https://horacio135.github.io/Vehicle-Control-Systems/#esc-direct-state) removes sensors and the estimator while retaining the ±3° ESC, ABS and TC. Lap: 47.112 s; maximum lateral CG error: 0.313 m. [Comparison and limitations](../PROJECT/Results/Controllers/Temporary_ESC_Steering_Direct_State_14/README.md).
