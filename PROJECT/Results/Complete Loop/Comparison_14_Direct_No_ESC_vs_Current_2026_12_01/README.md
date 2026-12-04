# 14-corner comparison: direct-state ABS/TC versus the complete current loop

[Results map](../README.md) · [Watch the official gallery recording](https://horacio135.github.io/Vehicle-Control-Systems/#video-40) · [Video](Comparison_2D_x1.mp4) · [Summary](Summary.json)

Both runs use the selected current plant, nominal tracking, speed planner and 14-corner circuit without changes to block equations. The first enables ABS and TC, disables ESC, and bypasses both sensors and estimation. The second uses the selected current configuration: ABS, TC, steering-priority ESC V1, sensors and the estimator, with reduced Q and R = diag([1 1].^2), seed 1.

| Configuration | Lap [s] | Maximum lateral CG error [m] | CG outside corridor [%] |

|---|---:|---:|---:|

| ABS + TC, no ESC, true-state feedback | 47.066 | 0.3317 | 0 |

| Current complete loop | 47.168 | 0.3602 | 0 |

The complete loop is 0.102 s slower; its position estimation RMSE is 0.1176 m and ESC intervenes for 3.282 s. Both finish. These results do not isolate ESC effectiveness because sensing/estimation and ESC change together. CG containment does not establish full-body cone clearance.

The synchronized 20 fps recording plays at normal speed (47.25 s including frame quantization). Left: orange direct-state car; right: blue complete-loop car and purple dotted estimated outline. Each finished car remains at its final position until the other finishes. The lower graph compares longitudinal speed.

## Data and reproduction

[Direct_No_ESC.mat](Direct_No_ESC.mat) contains the new baseline history. The complete-loop numerical result reproduces the [selected reference](../Selected_14_2026_11_30/README.md), whose history is stored once there. The summary records both fresh runs. Existing current settings remain selected.

```matlab

addpath('PROJECT/Tools');

compararCircuito14SinESC;

```

This reruns both cases and uses native MATLAB VideoWriter to render the comparison under the ignored Current State/Resultados directory. No dynamics, estimator or controller internals are changed.
