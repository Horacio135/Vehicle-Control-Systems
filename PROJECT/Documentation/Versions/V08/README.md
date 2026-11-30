# V08 · Approximate lock, recovery and plant interface

[← All stages](../README.md) · [Design decisions](../../Design_Decisions/README.md) · [Results](../../../Results/README.md)

## Problem and decision

Distinguish normal saturation from capacity loss under excessive braking and prepare controller integration.

## Implementation

A hysteretic mode adds speed-dependent capacity, rapid release recovery and zero lateral force during locking. Memories move into the 20-component z, leaving four inputs and two outputs.

**Source:** [CuatroruedasV8_bloqueo_ruedas.m](../../../Dynamic%20Model/Source%20Exports/CuatroruedasV8_bloqueo_ruedas.additions.m). The linked additions omit statements shared with P2. The source launcher reconstructs them locally from the single shared reference.

## Simulations and results

Evidence includes stopping after acceleration, a 50 ms brake release, two turns after 4 m of braking, and before/after state-interface comparisons. The straight-line record reaches 35.002 m/s and ends at 7.472 s including acceleration and braking; this is not braking time alone.

Artifacts are indexed in [Results](../../../Results/README.md). Recent metrics come from [summary_all_runs.csv](../../../Results/Numerical/summary_all_runs.csv), calculated over full-resolution records; exported temporal CSVs retain samples at approximately 20 Hz.

## Interpretation and limitations

The mode does not calculate physical lock. ABS/TCS and independent wheel actuation are absent. Hybrid V8 adds Pure Pursuit without changing the plant.

Each stage's evidence retains its own configuration. The entire history has not been rerun, and measurements are not transferred between versions.

**Code-only publication:** shared P2 statements are stored once in [minor improvements](../../../minor%20improvements/README.md). Historical source is reconstructed and hash-checked before execution; the `.additions.m` excerpts are not standalone programs.
