# Vehicle Control Systems

![Vehicle dynamics and coordinated control](gallery/assets/project_overview.svg)

![MATLAB R2026a](https://img.shields.io/badge/MATLAB-R2026a-0076A8)

![Selected simulation reference](https://img.shields.io/badge/Status-selected_reference-148F77)

**Four-wheel vehicle dynamics, sensing, estimation and coordinated ABS/TC/ESC for an academic Formula Student Driverless simulation.**

[Watch videos](https://horacio135.github.io/Vehicle-Control-Systems/) · [Project map](PROJECT/README.md) · [Current State](PROJECT/Current%20State/README.md) · [Results](PROJECT/Results/README.md)

## Use the portable current core

The portable core requires a caller-supplied scenario. The local 14-corner scenario and its renderer are excluded from this publication. From the repository root in MATLAB R2026a:

```matlab

% Supply escenario.pista, escenario.perfil and escenario.opciones first.

run(fullfile('PROJECT','Current State','FS_Horacio.mlx'));

```

The selected core uses noisy sensors, the existing seven-state estimator, ABS, TC and **ESC V3 with speed-dependent activation and motor cut during selective braking**. Selected 8 December 2026: Q = diag([0.02 0.02 0.0001 0.01 0.01].^2), R = diag([0.85 0.85].^2), seed 1. Simulated GPS noise remains 0.5 m per axis. [Selected configuration and latest verification](PROJECT/Current%20State/README.md). The previous November 14-corner reference and its 47.168 s video remain historical evidence with their original configuration.

## Navigate the project

| Starting point | Design and implementation | Evidence and operation |

|---|---|---|

| [Base and original proposal](PROJECT/base%20code/README.md#section-1) | [Development and decisions](PROJECT/Development/README.md#section-1) | [Results](PROJECT/Results/README.md) |

| [Chronology](PROJECT/Development/Chronology.md) | [Enabling minor improvements](PROJECT/Development/minor%20improvements/README.md) | [Current State](PROJECT/Current%20State/README.md) |

| [Project map](PROJECT/README.md) | [Tools and publication policy](PROJECT/Tools/README.md) | [Video gallery](https://horacio135.github.io/Vehicle-Control-Systems/) |

## Objectives and scope

The original aim is an academic Formula Student Driverless simulation that exposes tyre-force limits and evaluates vehicle-control coordination. The [initial proposal](PROJECT/base%20code/README.md#section-2) records the starting objectives; later scope additions remain identified as such.

| Objective / scope addition | Implementation and evidence |

|---|---|

| Model four-wheel planar motion, per-wheel forces and available adhesion | [Dynamics development](PROJECT/Development/Dynamics/README.md#section-1) and its recorded physical tests |

| Coordinate longitudinal/lateral commands with ABS, TC and ESC | [Controllers](PROJECT/Development/Controllers/README.md#section-1); selective braking and later steering-priority ESC |

| Evaluate behaviour with sensor error and state estimation | [Sensing and estimation](PROJECT/Development/Sensing%20and%20Estimation/README.md#section-1), covariance studies and full-loop recordings |

| Create references and manoeuvres that exercise the limits | [minor improvements](PROJECT/Development/minor%20improvements/README.md): speed mapping, Pure Pursuit calibration, demanding circuits and visualization |

| Integrate a portable system with emergency arbitration | [Current State](PROJECT/Current%20State/README.md); exact regression of the reference history and a separate emergency-coordination check |

These are demonstrated academic software capabilities, not experimental calibration or certification. The selected reference remains provisional; experimental tractor-support ESC V2 is not selected. Detailed decisions follow problem → alternatives → choice → implementation → evidence → limitations within Development.

## Validation limits

The model is an academic simulation, not experimental identification of a physical car. ABS/TC intentionally compare forces. Historical braking and tyre approximations retain their documented limits. Three-dimensional scenes visualize planar physics; corridor containment refers to the CG unless full-body clearance is explicitly tested.

Teaching documents and instructional prose are not distributed. Only permitted code and genuine code comments are retained. Historical scenarios keep their recorded settings and results; changing the selected configuration never relabels an older experiment.

## Latest development evidence — ESC V3

[Compare fixed and speed-dependent activation side by side](https://horacio135.github.io/Vehicle-Control-Systems/#esc-v3-comparison). With identical Q/R, noise settings, seed and motor-cut policy, the variable-threshold trial completes the 33-corner route in 198.912 s with 1.494 m maximum CG error and no CG departures, versus 207.552 s / 6.186 m with fixed thresholds. This demonstrates the importance of the change in this matched scenario; multi-seed robustness and full-body cone clearance remain unverified. [Implementation and decisions](PROJECT/Development/Controllers/ESC/README.md#esc-v3-speed-dependent-activation-6-december) · [Data and reproduction](PROJECT/Results/Controllers/ESC_V3_Speed_Thresholds_33_2026_12_06/README.md). On 8 December the user selected this V3 activation/motor-cut policy and Q/R as the new Current State reference. The recorded comparison keeps its original numerical results; a separate selection check uses the latest physical plant.
