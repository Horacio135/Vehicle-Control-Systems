# Emergency demand and ABS coordination

[Controllers](../README.md#section-1) · [Decision implementation](../../../Current%20State/emergencia.m) · [Coordinator](../../../Current%20State/controlador.m) · [Recorded check](../../../Results/Controllers/Emergency_ABS_Verification/README.md)

## Purpose and exact trigger

The inherited block requests emergency braking for a supplied static obstacle. It does not detect obstacles from simulated perception and does not create an evasive path. Input is estimated pose/longitudinal speed, obstacle coordinates, nominal steering, parameters and a persistent latch.

With the estimated obstacle displacement d and forward heading direction, it tests

$$d=\sqrt{(X_o-X)^2+(Y_o-Y)^2},\qquad
\mathrm{ahead}:\quad \cos\psi(X_o-X)+\sin\psi(Y_o-Y)>0.$$

For an obstacle ahead and vx>0.1 m/s, `TTC=d/vx`; otherwise TTC is infinite. The trigger is **strictly TTC < p.ttc_umbral**, selected at 2 s. This is an approximate static-obstacle indicator: Euclidean range divided by body forward speed, without obstacle velocity, path-intersection prediction or a lateral corridor gate. It is not a general collision-risk estimator during arbitrary side-slip or curved motion.

## Priority, persistence and output

Once triggered, `mem.latched` remains true until the caller explicitly resets that memory. Losing the detection or moving past the obstacle does not automatically clear it. The block requests `-p.Fx_brake_max`, selected at −5000 N total, while preserving the nominal steering angle. That steering output is not an implemented avoidance manoeuvre.

The portable coordinator substitutes this demand for normal longitudinal control, distributes braking using `[0.3 0.3 0.2 0.2]`, bypasses TC/ESC in emergency mode, and applies the same final stateful ABS to negative requests if ABS is enabled. Emergency priority therefore does not mean direct application of an unlimited brake force or bypass of ABS. The plant still determines actual contact transmission.

## Verification scope

The reference 14-corner scenario supplies no obstacle, so emergency stays inactive. A separate 150-step synthetic coordination regression matched the former emergency implementation exactly, exercised ABS and verified latch persistence after new detection was removed. It is not a new physical stopping-distance or obstacle-clearance validation.

The compact direct-state comparison is [Comparar_emergencia_ABS_sin_sensores.m](Comparar_emergencia_ABS_sin_sensores.m), with [controlTotalAnterior.m](controlTotalAnterior.m) in this same folder. It restores its matching pre-portable source from Git. Its recorded data and comparison image remain in Results. No extra video campaign or major thesis contribution is claimed for this limited verification block. Conclusions about stopping distance must distinguish ABS regulation from an ideal capacity limiter and from an uncontrolled locked-wheel case.
