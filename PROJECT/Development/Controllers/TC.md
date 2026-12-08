# Traction-control development

[Controllers](README.md#section-1) · [Runtime source](../../Current%20State/controlTC.m) · [Recorded modular comparisons](../../Results/Complete%20Loop/Modular_Integration/README.md#section-1)

## Problem, objective and selected approach

An excessive motor-force request must not be interpreted as force that the road necessarily transmits. The plant can saturate and lose effectiveness under excess demand; the traction controller reduces the requested rear driving force before that demand reaches the plant. Its objective is to limit excess acceleration demand, while leaving vehicle-stability recovery to ESC.

The academic design uses **requested force versus estimated contact capacity**, rather than a wheel-slip feedback regulator. This makes its intervention directly traceable to the per-wheel force model used throughout the project. The selected TC is an immediate force limiter with a configurable margin; it does not implement the release/hold/reapply cycle used by our ABS.

The implementation is stored once in [controlTC.m](../../Current%20State/controlTC.m). [controlador.m](../../Current%20State/controlador.m) supplies its estimated inputs, enforces equal nominal rear drive, and coordinates later ESC/ABS actions. Historical block extraction remains recoverable through the pinned source references described in [validation](Validation.md#section-1); it is not another active TC package.

## Interface and ownership of the input state

```matlab
[FxTraserasCorregidas,info] = controlTC(FxTraserasSolicitadas,zControl,p,dt);
```

| Input/output | Meaning |
|---|---|
| `FxTraserasSolicitadas` | Two rear-wheel requests, ordered rear-left/rear-right, in N. Positive means driving; negative means braking. |
| `zControl` | Twenty-element compatibility vector prepared by the coordinator. TC reads accelerations in positions 7–8 and the controller-owned braking-capacity factors in positions 13–16. |
| `p` | Mass, geometry, static loads, nominal friction, load-transfer split, recovery parameters and optional `tc_factor`. |
| `dt` | Positive integration step in seconds. |
| `FxTraserasCorregidas` | Corrected rear requests, preserving the input vector's orientation. These are commands, not measured transmitted forces. |
| `info` | Calculated loads, peak/effective capacities, limits and per-wheel limiting flags. |

Although the inherited numeric argument is named `z` inside the function, the complete loop passes **`est.zControl`, not the true 24-state plant vector**. The coordinator predicts its own braking memories using estimates and previous known commands. It may project estimated load-transfer accelerations to keep loads nonnegative before creating the compatibility vector. This is a nominal capacity prediction, not a sensor measurement of available friction or hidden tyre state.

TC returns no persistent memory of its own. Its history dependence enters through the supplied controller-owned capacity factors; nominal driver dynamics and other controller memories remain in their respective blocks.

## Calculation implemented in the code

### 1. Act only on positive driving requests

For each rear wheel, TC applies a limit only if the request is strictly positive. Zero and negative inputs pass through unchanged. If neither wheel requests traction, it returns immediately.

The normal coordinator calls TC only when TC is enabled and the total nominal force is positive. The function itself also protects against accidentally limiting a braking component when called independently.

### 2. Estimate vertical loads wheel by wheel

Using the accelerations supplied through `zControl`, the code calculates:

$$
\Delta F_x=\frac{m a_x h}{L},\qquad
\Delta F_{y,f}=\frac{k_{Roll}m a_y h}{t_f},\qquad
\Delta F_{y,r}=\frac{(1-k_{Roll})m a_y h}{t_r}.
$$

The load vector, ordered front-left, front-right, rear-left, rear-right, is:

$$
\mathbf F_z=\mathbf F_{z,0}
+[-\Delta F_x/2,-\Delta F_x/2,\Delta F_x/2,\Delta F_x/2]
+[-\Delta F_{y,f},\Delta F_{y,f},-\Delta F_{y,r},\Delta F_{y,r}].
$$

Here `h` is CG height, `L` wheelbase, `t_f/t_r` track widths, and `kRoll` the specified lateral-transfer split. The signs follow the project's coordinate convention. TC rejects nonfinite or negative resulting loads; it does not silently change the physical model to accommodate them.

The nominal peak magnitude at each contact is:

$$F_{peak,i}=\mu_i F_{z,i}.$$

### 3. Account for the inherited braking-capacity recovery factor

When driving resumes after braking, the code predicts one step of the existing fast release recovery:

$$
\eta_i^+=\eta_i+(1-e^{-dt/\tau_{release}})(1-\eta_i),\qquad
F_{max,i}=\eta_i^+ F_{peak,i}.
$$

The predicted factor is clamped between `p.brake_slide_ratio` and 1. The selected release constant is 0.01 s. TC does not write this prediction back into the plant or claim that this factor is measured wheel slip. This is compatibility with the chosen hybrid tyre/braking model.

### 4. Apply the 0.98 margin

For rear wheel `i`, with `c=p.tc_factor` and a default of 0.98:

$$
F_{limit,i}=cF_{max,i},\qquad
F_{TC,i}=\begin{cases}
\min(F_{request,i},F_{limit,i}),&F_{request,i}>0,\\
F_{request,i},&F_{request,i}\leq0.
\end{cases}
$$

The 2% margin is an academic tuning choice, not a manufacturer calibration or a guarantee of zero slip. Lower values are more conservative in requested force. A value above 1 permits requests beyond the predicted capacity; it does not prescribe a particular sideslip angle, oversteer level or lap-time improvement.

### 5. Preserve equal nominal rear motor allocation

The TC function computes two individual limits. Immediately afterwards, the coordinator applies:

```matlab
f(3:4) = min(f(3:4));
```

Thus the more constrained rear wheel sets the common post-TC drive request. For example, requests `[1200 1200]` N and capacities `[1000 1500]` N produce limits `[980 1470]` N. TC first returns `[980 1200]` N; the coordinator then requests **`[980 980]` N**. This is common motor-demand reduction, not independent nominal torque vectoring.

## Why TC does not replace ESC

The earlier design question was whether using combined contact capacity could make TC suppress lateral instability as if it were ESC. The selected implementation uses the radius `mu*Fz` and **does not subtract current lateral force** through a limit such as `sqrt((mu*Fz)^2-Fy^2)`.

Lateral acceleration still affects vertical load transfer, so turning can change a rear wheel's traction limit. That physically motivated load effect is distinct from controlling yaw or sideslip. TC does not use a yaw-error target, sideslip-error target or steering correction. It does not select a rear wheel to generate a stabilizing yaw moment.

The plant continues to couple longitudinal and lateral contact forces. Consequently, a request acceptable to this simplified TC can still leave insufficient lateral capability during aggressive steering. ABS/TC alone can therefore fail a demanding lane change; ESC has a separate recovery task. The nominal equal-rear rule also does not prohibit ESC from subsequently introducing differential net wheel demands.

## Coordination, in execution order

1. Longitudinal control requests a total force; positive nominal motor demand is divided equally between the rear wheels.
2. Enabled TC limits positive rear requests, and the coordinator applies the equal-rear minimum.
3. ESC may correct steering and request selective braking. Steering-only intervention does not itself cut traction. While any selective ESC brake remains applied, including release, the final V3 coordinator removes positive motor demand at both rear wheels. The earlier opposite-rear 50% policy is historical.
4. The single final ABS call regulates negative wheel requests, including ESC braking. The physical interface supports mixed force signs, but the selected V3 motor-cut policy prevents positive motor demand during selective ESC braking.
5. Active emergency demand takes priority, bypasses TC/ESC in the portable coordinator, and retains the final ABS path according to its enable switch.

The dynamic block receives the resulting four wheel-force requests and final steering angle. Actual transmitted forces can differ because of the plant's slip dynamics, adhesion limits and resistance terms.

## Evidence and what it establishes

| Recorded evidence | Relevant observation | Interpretation limit |
|---|---|---|
| [Retained Moose Test 02](../../Results/Controllers/Moose_Test_02/README.md) | ABS/TC enabled, ESC and sensing/estimation omitted; 352 TC-limited samples, zero ABS-limited samples; run terminates at 3.704 s after losing control. | Qualitative evidence that these aids do not guarantee lateral stability. It is not a successful avoidance, a certified moose test, or a complete isolated TC performance study. |
| [Earlier modular integration](../../Results/Complete%20Loop/Modular_Integration/README.md#section-1) | Preserves the contemporary controller/tyre comparisons and their successes and failures. | Those cases use their stated historical plants and interfaces; do not relabel them as tests of the latest complete loop. |
| [Selected complete loop](../../Results/Complete%20Loop/Selected_14_2026_11_30/README.md) | ABS, TC, steering ESC, sensors and estimation complete in 47.168 s. The portable refactor reproduces its history exactly. | Demonstrates integration, not the isolated lap-time benefit of TC or experimentally identified traction performance. |

## Diagnostics and limitations

`info.limitadas` identifies positive requests at or above the computed limit; equality also sets the flag. `info.activo` only indicates that a positive request exists, so it must not be interpreted as proof that force was reduced. The coordinator uses `any(info.limitadas)` for the recorded TC intervention flag.

The main limitations are nominal friction assumptions, estimated loads, immediate force clipping, no TC-specific actuator/recovery modulation, and no direct wheel-slip feedback. A 0.98 limit cannot compensate every estimation error or guarantee feasibility during combined slip. These are declared properties of the academic force-comparison controller. The retained design is intentionally simple and its scope is separate from ABS modulation and ESC stability regulation.
