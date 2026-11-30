# V01 · Initial dynamic model

[← All stages](../README.md) · [Design decisions](../../Design_Decisions/README.md) · [Results](../../../Results/README.md)

## Problem and decision

Compare kinematic and dynamic responses while retaining a planar chassis.

## Implementation

Per-contact forces, chassis transformations and yaw moments are calculated alongside aerodynamic and rolling resistance. Fx and Fy still have independent limits.

**Source:** [CuatroruedasV1_simulacion.m](../../../Dynamic%20Model/Source%20Exports/CuatroruedasV1_simulacion.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

## Simulations and results

The retained code additions and separately published results are the evidence; native teaching documents are excluded. No independent V1 numerical campaign is available; no error measurements are invented.

Artifacts are indexed in [Results](../../../Results/README.md). Recent metrics come from [summary_all_runs.csv](../../../Results/Numerical/summary_all_runs.csv), calculated over full-resolution records; exported temporal CSVs retain samples at approximately 20 Hz.

## Interpretation and limitations

Independent force limits do not correctly share adhesion under combined demands. This motivates V3.

Each stage's evidence retains its own configuration. The entire history has not been rerun, and measurements are not transferred between versions.

**Code-only publication:** shared P2 statements are stored once in [minor improvements](../../../minor%20improvements/README.md). Historical source is reconstructed and hash-checked before execution; the `.additions.m` excerpts are not standalone programs.
