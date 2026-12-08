<a id="section-1"></a>

# ABS development

[Overview](#section-1) · [Design, research and tests](#section-2) · [Initial limiter](#section-3)

[Controllers](../README.md#section-1) · [Design and research](README.md#section-2) · [Runtime source](../../../Current%20State/controlABS.m) · [Results](../../../Results/Controllers/Modulated_ABS/README.md#section-1)

The controller compares requested braking magnitude with the wheel's estimated available force. The selected version activates at 0.98 of capacity and uses release, hold and reapply phases rather than an instantaneous clamp. Its initial lower target is 0.80 of capacity, with 30/10/60 ms phase settings. These are academic force-based parameters, not an identified production slip regulator.

The [initial instantaneous limiter](controlABS_instantaneo.m) is retained as unique developmental code. [Previous-package notes](README.md#section-3) and the recorded comparisons retain their original configuration. Shared dynamics, sensing and other blocks are not copied alongside each ABS version.


## Current ABS implementation

The executable [controlABS.m](../../../Current%20State/controlABS.m) receives four wheel requests, controller-prepared `zControl`, parameters and explicit per-wheel memory. Negative force means braking. Positive/zero requests pass through and reset only their channel. Its capacity uses the same quasi-static load-transfer expressions as the [TC derivation](../TC.md#calculation-implemented-in-the-code), but takes the supplied braking factor directly:

$$F_{max,i}=\eta_{brake,i}\mu_i F_{z,i},\qquad
F_{out,i}=-\min(|F_{request,i}|,a_iF_{max,i})$$

for braking channels. It does not subtract lateral force and does not directly observe wheel slip. Invalid vertical loads raise an error; zero capacity gives zero braking output for that channel. The capacity model is controller-owned, not a hidden read of true tyre memory.

With `c=0.98`, `X=0.80`, the idle phase caps braking at cFmax. Reaching `|Frequest|>=cFmax` sets the release phase at its starting factor c; it does not jump immediately to X. Elapsed phase time drives these linear factors:

| Phase | Factor a_i | Duration |
|---|---|---:|
| Release | c − (c−X)t/T_release | 30 ms |
| Hold | X | 10 ms |
| Reapply | X + (c−X)t/T_reapply | 60 ms |

Continuing excess demand repeats the nominal 100 ms phase sequence. This is not a universal real ABS frequency. If a smaller negative request remains during a cycle, output is still bounded by that request; modulation memory can continue even when it is not reducing the requested magnitude. A released/nonnegative channel resets immediately. The helper consumes the whole dt across phase boundaries, rather than losing part of a step.

The factor is ramped; absolute force need not be continuous when the request or estimated capacity changes. This is force-command modulation, not a hydraulic-pressure/valve model. Carrying `mem.factor`, `mem.fase` and `mem.tiempoFase` is mandatory during braking. `info.activo` means braking is present; `limitadas` means an actual magnitude reduction, while `modulando` identifies the phase state. They are not interchangeable intervention counts.

The selected portable coordinator combines normal, ESC or emergency braking demands before its **single final ABS call**. Emergency does not bypass this ABS path. Its 150-step synthetic regression checked priority and latch behaviour against the former emergency coordinator; it did not measure a new stopping distance.

The [recorded ABS comparison](../../../Results/Controllers/Modulated_ABS/README.md#section-1) keeps TC on in both cases: 49.250 s with ABS off and 47.294 s with modulation on. The bench comparison to an ideal instantaneous limiter goes the other way for straight stopping distance: 23.164 m with modulation versus 20.696 m with the ideal limiter. These are different comparisons. Neither result supports a universal claim that periodic release always shortens stopping distance. The original source/calibration discussion and dated design decision follow below.

---

<a id="section-2"></a>

## Modulated ABS and working estimator configuration

### Decision and scope

On 27 November the user approved replacing the instantaneous force limiter with stateful wheel-by-wheel braking modulation, archiving the previous package, then comparing ABS off/on with **TC on in both**. The physical plant and TC remain unchanged. Sensors and EKF equations, sensor noise, R and P0 remain unchanged. The selected working Q is again `diag([.001 .001 .00001 .003 .003].^2)`, following the explicit decision to use the configuration that completes the course at that historical stage. Q/R adjustment was subsequently permitted; Current State records the final V3 setting: Q sigma [.02 .02 .0001 .01 .01], R sigma [.85 .85].

The earlier Q-restoration record is historical. A [restored-Q rerun](../../../Results/Supporting%20Systems/Estimator_Q_Restored/README.md) fails at 6.046 s. The [four-case X/Y-only sweep](../../../Results/Supporting%20Systems/Estimator_Q_XY_Study/README.md#section-1) also fails in every case. This does not establish a unique cause or a minimal successful Q. Q is process uncertainty, distinct from sensor-noise covariance R; no sensor errors were reduced for this update.

### Force command and state machine

For each wheel, retain the existing capacity calculation `Fmax = eta_brake * mu * Fz`, with the same load transfer. The output braking magnitude is bounded by the driver request and `factor * Fmax`. No lateral-force subtraction has been added to ABS. Channels use the established order `[DI DD TI TD]`.

| Parameter | Selected initial value | Role |

|---|---:|---|

| Activation factor | 0.98 | Starts modulation when requested braking reaches this fraction of current Fmax |

| Discharge factor X | 0.80 | Partial release target |

| Discharge duration | 30 ms | Linear 0.98→0.80, normalized slope −6/s |

| Hold duration | 10 ms | Keep the lower factor |

| Rebuild duration | 60 ms | Linear 0.80→0.98, normalized slope +3/s |

Persistent excess demand repeats the nominal 100 ms cycle (10 Hz). Each wheel has independent factor, phase and elapsed-time memory. Positive/zero commands pass through and reset that channel. At the original 27 November integration stage emergency bypassed the aids; this was superseded by the shared ABS-in-emergency path described above. Rear motor force remains equally split, with individual braking commands.

`controlABS` now returns `[FxCorregidas, info, mem]` from `(FxSolicitadas,z,p,mem,dt)`. Braking requires explicit carried memory; an old stateless braking call raises an explanatory error. Nonbraking legacy calls remain valid. The earlier `controlTotal` carried this memory and read `p.abs.habilitado`; the portable coordinator now carries it in its own aid memory and uses its ABS switch. Disabling ABS does not disable TC. Changes in capacity or driver request can still change absolute output immediately: the ramp is on the normalized factor, not a hydraulic pressure actuator.

### Evidence and calibration limits

The public literature supports release/hold/rebuild architecture and millisecond actuation, but does **not** identify a universal X or force-ramp profile for Formula Student or Brembo racing ABS. These values are **project design assumptions**, not measured motorsport calibration.

- [Ferro, 2014, institutional record](https://scholar.tecnico.ulisboa.pt/records/UQtafsgSBvTm7n_HqCGMUaRj52gbTPsI3U6b?lang=en) and [simulation paper](https://repositorio.uisek.edu.ec/bitstream/123456789/2674/19/2014%20Dise%C3%B1o%20y%20simulaci%C3%B3n%20de%20un%20esquema%20de%20control%20de%20ABS.pdf): Formula Student FST05e cascade slip/pressure control, PWM at 50 Hz. PWM frequency is not a full ABS-cycle frequency, and pressure ratios cannot be treated directly as force/capacity ratios.

- [Bosch Motorsport M5 data sheet](https://www.bosch-motorsport.de/content/downloads/raceparts/Resources/pdf/Data%20Sheet_70612107_ABS_M5_Kit.pdf): per-wheel valves and wheel-speed/pressure/IMU signals with application-specific calibration; no public X or equivalent force ramps.

- [Bakirci and Katadzic, Chalmers, 2014](https://publications.lib.chalmers.se/records/fulltext/211567/211567.pdf), printed p.28/table 7: a secondary Bosch timing example motivates a 30 ms discharge scale, not a Formula Student or M5 calibration. The separate bump-mitigation timing table is not an ABS-cycle specification.

- [Bosch ABS overview](https://www.bosch-mobility.com/en/solutions/braking-systems/antilock-braking-system/) and [Brembo motorsport components](https://www.brembo.com/en/motorsport/powersport): general modulation/component context, no transferable X/force-ramp calibration.

X=.80 lies below the plant's existing .90 unlock threshold with margin. The 10 ms hold and 60 ms rebuild are initial choices. This remains a **force-capacity approximation**, with no new wheel-slip feedback or hydraulic plant and no racing validation. No ESC yaw controller has been added.

### Verification and outcomes

[Bench and circuit evidence](../../../Results/Controllers/Modulated_ABS/README.md#section-1) records phase timing, independent channels, reset behaviour, matching 1/2 ms discretizations and the full-loop comparison. With TC on in both, ABS off completes in 49.250 s with 2.016 m maximum path error; modulated ABS on completes in 47.294 s with 0.35427 m maximum error. Both use the same seed and noisy estimated loop. This supports the current simulation comparison, not general optimality or cone-clearance certification.

The previous complete package is [archived](README.md#section-3). Historical videos retain their original controller and Q context.

---

<a id="section-3"></a>

## Package before modulated ABS

Complete previous block and MATLAB script snapshot, archived before the 27 November ABS update. It has the original instantaneous ABS force limiter and the successful reduced-Q configuration. The active package is [Current State](../../../Current%20State/README.md).

Source equations are preserved; no new results are attributed to this archived snapshot. Do not recursively add this directory to the active MATLAB path.
