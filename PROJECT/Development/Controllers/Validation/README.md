# Validation and recorded protocols

[Controllers](../README.md) · [Selected reference](../../../Current%20State/README.md) · [Results](../../../Results/README.md)

The selected package was replayed after reorganization: 47.168 s with sensing/estimation and 47.112 s with direct state. The ESC V2 tractor-support block remains a separate experiment.

Earlier packages are restored from the clean Git source reference in [recorded_scenarios.json](recorded_scenarios.json), preserving their exact control/estimator versions instead of duplicating complete folders:

```matlab
addpath('PROJECT/Tools');
runHistoricalScenario('complete_loop_33');
```

Other IDs are `selective_esc_moose`, `tracking_moose`, `abs14_before_steering` and `initial_plant_template`. The restoration creates a temporary local code copy and restores MATLAB's previous path afterwards. Full Git history is required; use `git fetch --unshallow` for a shallow clone before restoring historical sources.

[Moose tracking](Tracking_Moose.md), [selective ESC moose](Selective_Braking_Moose.md) and [33-corner integration](Recorded_33_Corner_Integration.md) retain their historical assumptions. Their recorded results must not be relabelled as tests of the latest selected controller.
