# Simulation video gallery

[Watch the gallery](https://horacio135.github.io/Vehicle-Control-Systems/#current).

The first official recording is the **33-corner complete loop with noisy sensors, EKF, ABS, TC and ESC**: 191.074 s lap, 0.505 m maximum actual path error and 0.154 m position estimation RMSE. Blue is the actual vehicle and the orange dotted outline is its estimated pose. This is the same video previously offered for temporary access, now promoted to official evidence. [Scope, data and reproduction](../PROJECT/Results/Complete%20Loop/Extreme_33_Corners/README.md#section-1).

There are 29 players: seven component-test recordings, nine official recordings, two matched ESC-comparison players, one ESC development trial, one temporary trial, one diagnostic and eight historical milestones. Additional recordings remain available through archive links. The perfect-state ESC moose test and fourteen-corner ABS comparisons retain their own configurations. The four additional extreme-circuit videos are linked in the archive rather than expanding the compact featured grid; their captions identify perfect-state inputs explicitly.

The selected reference is now the fourteen-corner complete loop with steering-priority ESC V1, reduced Q and R = diag([1 1].^2), with sensors, estimation, ABS and TC enabled. It completes the lap in 47.168 s. [Configuration, evidence and reproduction](../PROJECT/Results/Complete%20Loop/Selected_14_2026_11_30/README.md). This is a validated reference, not a frozen final release; experimental tractor-support ESC V2 is excluded.

Edit `catalog.json` and synchronize the embedded catalogue in `index.html`; run `python gallery/build_gallery.py`. The existing workflow validates and deploys media to GitHub Pages. Videos load only after Play is clicked. Publishing or rendering does not alter any dynamics/controller equations.

## Official 1 December comparison

The new synchronized 14-corner recording compares direct-state ABS/TC without ESC against the selected current complete loop. Both finish: 47.066 and 47.168 s. [Results and reproduction](../PROJECT/Results/Complete%20Loop/Comparison_14_Direct_No_ESC_vs_Current_2026_12_01/README.md).

The original-Q steering-priority ESC video and its direct-state counterpart are now official gallery recordings, retaining their original configurations. The former 100/50/25% rear-traction video has been removed from the gallery catalogue, including archive links; repository evidence remains available for traceability. The new five-case R comparison is explicitly temporary, pending review.

## Temporary 4 December R comparison

[Watch the five-car comparison](https://horacio135.github.io/Vehicle-Control-Systems/#r-sweep-14-temporary). Original Q, sigma R from 0.75 to 0.95 in steps of 0.05, seed 1, with the full sensing/estimation and ABS/TC/ESC loop. [Configuration and recorded metrics](../PROJECT/Results/Supporting%20Systems/R_Sweep_14_2026_12_04/README.md).

## ESC motor-cut trial — 5 December

[Watch the 33-corner recording](https://horacio135.github.io/Vehicle-Control-Systems/#esc-motor-cut-33). The experimental coordination change extends progress to 97.48% without completing the lap. [Configuration and comparison](../PROJECT/Results/Controllers/ESC_Motor_Cut_33_2026_12_05/README.md). The gallery includes a Spanish personal annotation requested by the project author; other new documentation is English.

## Matched fixed-threshold / V3 comparison — 6 December

[Play both videos on one simulation-time clock](https://horacio135.github.io/Vehicle-Control-Systems/#esc-v3-comparison). The fixed source is encoded x2 and slowed to media rate 0.5; V3 is encoded x1 and played at 1.0. Both advance at normal simulation speed. The paired test demonstrates the importance of speed-aware ESC activation in this scenario, while retaining the unchanged brake gate and ±3° steering limit. [Metrics, histories, source and limitations](../PROJECT/Results/Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md).

The ESC threshold pair also supports individual playback through each card’s button and native video controls. Both individual and paired playback use normal simulation speed; Play both restores the shared simulation-time clock.

## Component tests — 7 December

The new sections group [two dynamics tests](https://horacio135.github.io/Vehicle-Control-Systems/#dynamics-tests), [one ABS development braking test](https://horacio135.github.io/Vehicle-Control-Systems/#abs-tests) and [two TC tests](https://horacio135.github.io/Vehicle-Control-Systems/#tc-tests). All run at normal simulation speed and load individually on demand. The combined steering/braking video is placed in ABS as requested, with an explicit caption that it compares physical models and ABS is disabled. The tight-turn and standing-start recordings compare TC off/on; ESC is disabled. Existing ESC sections and synchronized playback remain available.

## ESC ice tests — 7 December

[Watch the new ESC tests section](https://horacio135.github.io/Vehicle-Control-Systems/#esc-tests). The curve recording retains ABS and TC on in both cars, with a constant speed reference. The latest straight recording has TC off, nominal steering held at zero for 30 m, then Pure Pursuit restored. Both compare ESC V3 off/on and exclude sensing/estimation. [Configurations, metrics and limitations](../PROJECT/Results/Controllers/ESC_Split_Mu_Ice_2026_12_07/README.md). These are official gallery recordings, not temporary entries; they do not change the selected Current State.
