# Simulation video gallery

[Watch the gallery](https://horacio135.github.io/Vehicle-Control-Systems/).

The **33-corner complete loop with noisy sensors, EKF, ABS, TC and ESC** records: 191.074 s lap, 0.505 m maximum actual path error and 0.154 m position estimation RMSE. Blue is the actual vehicle and the orange dotted outline is its estimated pose. This is the same video previously offered for temporary access, now promoted to official evidence. [Scope, data and reproduction](../PROJECT/Results/Complete%20Loop/Extreme_33_Corners/README.md#section-1).

The page runs from earliest development at the top to latest validation at the bottom. Its 30 players and 19 additional source recordings are placed in chronological stages. Historical, diagnostic, official and temporary badges describe status, not page order; source-only recordings appear in expandable lists at their own stage. The synchronized ESC V3 pair remains together. No video has been removed or relabelled as a newer model. The perfect-state ESC moose test and fourteen-corner ABS comparisons retain their own configurations. The four additional extreme-circuit videos are linked in the archive rather than expanding the compact featured grid; their captions identify perfect-state inputs explicitly.

The November fourteen-corner reference used steering-priority ESC V1, reduced Q and R = diag([1 1].^2), with sensors, estimation, ABS and TC enabled, completing in 47.168 s. It is now historical: on 8 December the user selected ESC V3 and Q sigma [.02 .02 .0001 .01 .01], R sigma [.85 .85]. [Configuration, evidence and reproduction](../PROJECT/Results/Complete%20Loop/Selected_14_2026_11_30/README.md). That November recording remains historical; the final V3 reference is now frozen; experimental tractor-support ESC V2 is excluded.

Edit `catalog.json` and synchronize the embedded catalogue in `index.html`; maintain `development_order`, `stage` and `container`, then run `python gallery/build_gallery.py`. The build checks sequential development order and valid stage containers. The existing workflow validates and deploys media to GitHub Pages. Videos load only after Play is clicked. Publishing or rendering does not alter any dynamics/controller equations.

## Official 1 December comparison

The new synchronized 14-corner recording compares direct-state ABS/TC without ESC against the selected current complete loop. Both finish: 47.066 and 47.168 s. [Results and reproduction](../PROJECT/Results/Complete%20Loop/Comparison_14_Direct_No_ESC_vs_Current_2026_12_01/README.md).

The original-Q steering-priority ESC video and its direct-state counterpart are now official gallery recordings, retaining their original configurations. The former 100/50/25% rear-traction video has been removed from the gallery catalogue, including archive links; repository evidence remains available for traceability. The five-case R comparison is retained as a closed historical diagnostic, not a pending decision.

## Historical 4 December R comparison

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

## Chronological presentation

1. Early V5 dynamics and V8–V12 tracking/planning.
2. Modular ABS/TC integration and longitudinal Pacejka.
3. First failed sensing/estimation loop, then reduced-Q improvement.
4. ABS/TC functional-boundary test and modulated ABS.
5. First selective-braking ESC and 33-corner integration.
6. Steering-priority ESC, covariance studies and selected November reference.
7. The 1 December direct-state/complete-loop comparison.
8. The 4–5 December covariance and motor-coordination trials.
9. The 6 December matched fixed-threshold/V3 pair.
10. The 7 December final-plant dynamics comparisons.
11. The final-model combined-steering/braking test.
12. The latest TC standing-start and tight-turn tests.
13. The latest one-sided-ice ESC curve and straight tests.

Early recordings without a documented calendar date follow development stage rather than an invented date. Later comparisons against the original bicycle stay with their final-model validation campaign. Existing section and recording anchors remain available; old general archive links lead to the earliest stage, with source recordings distributed throughout the chronology. The selected Current State is not promoted or replaced by this presentation change.

**8 December selection check:** the V3/Q-R decision and its 33-corner numerical check precede the final integrated 14-corner recording. [Latest-plant outcome and limitations](../PROJECT/Results/Complete%20Loop/Selection_V3_2026_12_08/README.md). Existing videos retain their original code, Q/R and outcomes.

## Final validation and delivery — 8 December

The last gallery section is the [official final 14-corner full-loop recording](https://horacio135.github.io/Vehicle-Control-Systems/#final-validation): 47.530 s, 0.489 m maximum CG error, no CG samples outside the corridor, 0.197 m estimation RMSE. [Metrics and limits](../PROJECT/Results/Complete%20Loop/Final_14_2026_12_08/README.md) · [Report and presentation](../PROJECT/Results/Final_Delivery/README.md). The project is complete within its academic simulation scope; no temporary/pending-review gallery item remains.
