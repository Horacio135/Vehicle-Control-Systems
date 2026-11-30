# ABS development

[Controllers](../README.md) · [Design and research](Design.md) · [Runtime source](../../Current%20State/Control/controlABS.m) · [Results](../../Results/Controllers/Modulated_ABS/README.md)

The controller compares requested braking magnitude with the wheel's estimated available force. The selected version activates at 0.98 of capacity and uses release, hold and reapply phases rather than an instantaneous clamp. Its initial lower target is 0.80 of capacity, with 30/10/60 ms phase settings. These are academic force-based parameters, not an identified production slip regulator.

The [initial instantaneous limiter](History/Instantaneous/controlABS.m) is retained as unique developmental code. [Previous-package notes](History/Before_Modulation.md) and the recorded comparisons retain their original configuration. Shared dynamics, sensing and other blocks are not copied alongside each ABS version.
