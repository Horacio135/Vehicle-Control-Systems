# Controller development

[Project map](../README.md) · [Selected runtime](../Current%20State/README.md) · [Controller results](../Results/Controllers/README.md)

This directory explains the project's main control development. The selected executable blocks live once in Current State. Historical laws, test protocols and experimental variants are stored here only when they add unique implementation or design evidence.

| Area | Development and status |
|---|---|
| [ABS](ABS/README.md) | Force limiter, 0.98 activation margin and stateful release/hold/reapply modulation; selected |
| [TC](TC/README.md) | Positive rear-traction limitation with equal motor allocation; selected prior force-based law |
| [ESC](ESC/README.md) | Selective braking, traction coordination and steering-priority recovery; steering V1 selected, tractor-support V2 experimental |
| [Emergency](Emergency/README.md) | Existing emergency demand routed through ABS; compact software regression |
| [Validation](Validation/README.md) | Recorded scenarios, restoration references and comparisons |

[Initial extraction](History/Initial_Extraction.md) documents the earlier block interfaces. Obsolete complete Blocks/Archive packages are recovered from the clean historical Git snapshot when needed; they are not alternative current packages.

The portable coordinator is now `Current State/controlador.m`: nominal control, TC, steering ESC, emergency arbitration and one shared final ABS application. Helpers are local to their owning block. See [portable architecture](../Documentation/Portable_Architecture_2026_12_03.md).
