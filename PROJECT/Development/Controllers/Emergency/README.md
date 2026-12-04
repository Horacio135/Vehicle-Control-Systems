# Emergency-block integration

[Controllers](../README.md) · [Selected coordinator](../../../Current%20State/controlador.m)

The reviewed update routes the emergency braking request through the same stateful ABS before sending forces to the plant. Emergency demand retains priority and its existing latch; TC is not used to limit braking. The default 14-corner run has no obstacle and does not exercise this mode.

The compact direct-state regression and previous coordinator are under Tests. Its small stored comparison is in [Results](../../../Results/Controllers/Emergency_ABS_Verification/README.md). This is a software verification item, not a separate principal project contribution or video campaign.

As of 3 December, the portable `controlador.m` integrates this emergency demand with the shared final ABS. The reference circuit leaves it inactive. Synthetic coordination regression matched the preceding emergency path for 150 steps; no new stopping-distance experiment is claimed.
