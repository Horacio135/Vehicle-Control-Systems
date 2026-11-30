# ESC development

[Controllers](../README.md) · [Selected source](../../Current%20State/Control/controlEstabilidadDireccion.m) · [Coordinator](../../Current%20State/Control/coordinarAyudasExtremo.m)

The progression is selective-braking ESC, improved traction coordination, then steering-priority recovery with selective-braking support. [Selective-braking theory](Selective_Braking_Theory.md), [professional steering-intervention research](ESC_Steering_Intervention_Research.md) and the [29 November implementation record](ESC_Steering_V1_Implementation.md) preserve the reasoning and sources.

The selected configuration is steering V1 at ±3°, reduced Q and R=[1 1] before squaring. A 0.30 s approximate predictor updates every 10 ms and evaluates steering candidates with strict viability priority. Steering-only intervention keeps the post-TC motor demand. Net rear braking replaces that wheel's positive demand and retains 50% traction on the opposite rear wheel. [Current State](../../Current%20State/README.md) defines the exact active settings.

## Experimental tractor support V2

[Source and checks](Experimental/Tractor_Support_V2/README.md) adds a light brake-equivalent subtraction while both rear net forces stay positive. It seeks a small correcting yaw moment to assist steering before net selective braking. The prototype passed sign, bounds, ramp, selector and short plant checks. **It has no validated complete lap and is not selected.**

No abandoned circuit or controller candidate is silently substituted into the selected state. Each retained result identifies its own configuration.
