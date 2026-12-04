<a id="section-1"></a>

# Modular integration and tyre experiments

[← Results](../../README.md) · [Current full loop](../Closed_Loop/README.md#section-1) · [Design rationale](../../../Development/Dynamics/README.md#section-2)

| Stage | What it records |

|---|---|

| [Initial](README.md#section-4) | Early ABS/TC integration and realtime 2D/3D renderings |

| [Pure Pursuit](README.md#section-6) | Tracking refinement and contemporary simulations |

| [Discarded longitudinal eta](README.md#section-2) | Rejected loss-factor experiment |

| [Traction characterization](README.md#section-7) | Illustrative slip curves |

| [Pacejka V1](README.md#section-5) | Longitudinal rotational model, including braking |

| [Discarded V2](README.md#section-3) | Lateral/combined extension that fails the circuit |

| [Traction-only](README.md#section-8) | Selected hybrid before Ackermann |

The [earlier realtime 3D video](Initial__ABS_TC_realtime_3D.mp4) and [2D video](Initial__ABS_TC_realtime_2D.mp4) are historical integration evidence. They do not use the current seven-state EKF. Later 3D work has not been rendered for the current complete loop.

Identical media are stored once. The [artifact manifest](../../../Tools/Provenance/Before_Reorganization/closed_loop_artifact_manifest.json) maps duplicate originals to their published file. All numerical findings are simulation-specific and lack experimental tyre identification.

---

<a id="section-2"></a>

## Discarded longitudinal eta experiment

The old rear lateral-loss factor was also applied to longitudinal force. This produced a large initial TC benefit but was rejected as a complete physical recovery law.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [longitudinal_eta_checks.json](Discarded_Longitudinal_Eta__longitudinal_eta_checks.json)

---

<a id="section-3"></a>

## Discarded combined Pacejka V2

Pure lateral Magic Formula and uncalibrated combined-slip weights. Both circuit cases exceed the 10 m abandonment threshold; neither time is a completed lap.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [Comparacion_Pacejka_V2_ABS_TC_2D_previa.png](Discarded_Pacejka_V2__Comparacion_Pacejka_V2_ABS_TC_2D_previa.png)

- [comparison.png](Discarded_Pacejka_V2__comparison.png)

- [Discarded_Pacejka_V2_ABS_TC_2D.mp4](Discarded_Pacejka_V2__Discarded_Pacejka_V2_ABS_TC_2D.mp4)

- [discarded_v2_tire_curves.png](Discarded_Pacejka_V2__discarded_v2_tire_curves.png)

- [histories.mat](Discarded_Pacejka_V2__histories.mat)

- [pacejka_v2_checks.json](Discarded_Pacejka_V2__pacejka_v2_checks.json)

- [summary.csv](Discarded_Pacejka_V2__summary.csv)

---

<a id="section-4"></a>

## Initial modular integration

Early direct-state ABS/TC comparison. The 2D/3D realtime videos belong to the pre-Pacejka, pre-Ackermann, pre-EKF configuration.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [abs_control_checks.json](Initial__abs_control_checks.json)

- [ABS_TC_2D_previa.png](Initial__ABS_TC_2D_previa.png)

- [ABS_TC_3D_previa.png](Initial__ABS_TC_3D_previa.png)

- [ABS_TC_comparison_2D.mp4](Initial__ABS_TC_comparison_2D.mp4)

- [ABS_TC_realtime_2D.mp4](Initial__ABS_TC_realtime_2D.mp4)

- [ABS_TC_realtime_3D.mp4](Initial__ABS_TC_realtime_3D.mp4)

- [block_checks.json](Initial__block_checks.json)

- [Comparacion_ABS_TC_2D_previa.png](Initial__Comparacion_ABS_TC_2D_previa.png)

- [comparison.png](Initial__comparison.png)

- [Demanda.png](Initial__Demanda.png)

- [diagnostics.png](Initial__diagnostics.png)

- [extraction_checks.json](Initial__extraction_checks.json)

- [histories.mat](Initial__histories.mat)

- [summary.csv](Initial__summary.csv)

- [traction_control_checks.json](Initial__traction_control_checks.json)

---

<a id="section-5"></a>

## Longitudinal Pacejka V1

Rotational wheel dynamics and longitudinal Magic Formula, including braking in this experimental branch. It is not the final traction-only selection.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [Comparacion_Pacejka_ABS_TC_2D_previa.png](Pacejka_V1__Comparacion_Pacejka_ABS_TC_2D_previa.png)

- [comparison.png](Pacejka_V1__comparison.png)

- [histories.mat](Pacejka_V1__histories.mat)

- [Pacejka_V1_ABS_TC_2D.mp4](Pacejka_V1__Pacejka_V1_ABS_TC_2D.mp4)

- [pacejka_v1_checks.json](Pacejka_V1__pacejka_v1_checks.json)

- [summary.csv](Pacejka_V1__summary.csv)

---

<a id="section-6"></a>

## Pure Pursuit adjustment

Lookahead refinement and the contemporaneous eta experiment. Identical media shared with the initial index are deduplicated; see the parent video catalog.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [ABS_TC_2D_previa.png](PurePursuit_Adjustment__ABS_TC_2D_previa.png)

- [ABS_TC_3D_previa.png](PurePursuit_Adjustment__ABS_TC_3D_previa.png)

- [ABS_TC_comparison_2D.mp4](PurePursuit_Adjustment__ABS_TC_comparison_2D.mp4)

- [Comparacion_ABS_TC_2D_previa.png](PurePursuit_Adjustment__Comparacion_ABS_TC_2D_previa.png)

- [comparison.png](PurePursuit_Adjustment__comparison.png)

- [cone_checks.csv](PurePursuit_Adjustment__cone_checks.csv)

- [diagnostics.png](PurePursuit_Adjustment__diagnostics.png)

- [fine_tuning.csv](PurePursuit_Adjustment__fine_tuning.csv)

- [histories.mat](PurePursuit_Adjustment__histories.mat)

- [initial_tuning.csv](PurePursuit_Adjustment__initial_tuning.csv)

- [summary.csv](PurePursuit_Adjustment__summary.csv)

---

<a id="section-7"></a>

## Traction characterization

Illustrative force–slip curves and recovery scenarios. These are model examples, not measured tyre data.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [illustrative_dry_tarmac_pacejka.csv](Traction_Characterization__illustrative_dry_tarmac_pacejka.csv)

- [illustrative_histories.csv](Traction_Characterization__illustrative_histories.csv)

- [traction_characterization.pdf](Traction_Characterization__traction_characterization.pdf)

- [traction_characterization.png](Traction_Characterization__traction_characterization.png)

---

<a id="section-8"></a>

## Traction-only Pacejka selection

Pacejka acts only on rear driving slip; historical braking is restored. These results precede Ackermann and the full sensing/estimation loop.

[← Modular results](README.md#section-1)

### Recorded artifacts

- [comparison.png](Traction_Only__comparison.png)

- [histories.mat](Traction_Only__histories.mat)

- [summary.csv](Traction_Only__summary.csv)

- [traction_only_checks.json](Traction_Only__traction_only_checks.json)
