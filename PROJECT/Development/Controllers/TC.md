# Traction-control development

[Controllers](README.md#section-1) · [Runtime source](../../Current%20State/controlTC.m) · [Recorded modular comparisons](../../Results/Complete%20Loop/Modular_Integration/README.md#section-1)

The selected TC limits positive rear traction requests to a configurable 0.98 fraction of estimated available longitudinal capacity. It does not regulate braking and does not subtract lateral force as an ESC stability target. Equal rear motor allocation uses the tighter limit of the driven wheels; ESC can subsequently introduce a differential action.

The project retained this force-based TC rather than the later discarded alternative. The archived first block extraction is available through the clean Git reference in Validation; identical active code is not repeated here. The moose tests demonstrate that TC/ABS do not replace ESC's stability task. Scope and limitations remain academic force comparison, not production wheel-slip feedback.
