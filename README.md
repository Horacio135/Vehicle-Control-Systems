# Vehicle Control Systems

![Vehicle dynamics and coordinated control](PROJECT/Documentation/assets/project_overview.svg)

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

The 14-corner loop uses noisy sensors, the existing seven-state estimator, ABS, TC and steering-priority ESC. Selected Q = diag([0.001 0.001 0.00001 0.003 0.003].^2), R = diag([1 1].^2), seed 1. Simulated GPS noise remains 0.5 m per axis. Recorded lap **47.168 s**, maximum actual path error **0.360 m**, position-estimation RMSE **0.118 m**. [Configuration and reproduction](PROJECT/Current%20State/README.md).

## Navigate the project

| Starting point | Development | Evidence and operation |
|---|---|---|
| [Base code](PROJECT/base%20code/README.md) | [Dynamic model](PROJECT/Dynamic%20Model/README.md) | [Results](PROJECT/Results/README.md) |
| [Methodology and history](PROJECT/Documentation/README.md) | [Controllers](PROJECT/Controller%20Development/README.md) | [Current State](PROJECT/Current%20State/README.md) |
| [Source publication policy](PROJECT/Tools/README.md#source-only-publication) | [Minor improvements](PROJECT/minor%20improvements/README.md) | [Tools](PROJECT/Tools/README.md) |

The selected state is provisional until the project is formally frozen. ESC V2 with light brake-equivalent tractor support is stored as a block-verified experiment; it is not the default and has no validated lap. [Experimental status](PROJECT/Controller%20Development/ESC/README.md).

## Scope

The model is an academic simulation, not experimental identification of a physical car. ABS/TC intentionally compare forces. Historical braking and tyre approximations retain their documented limits. Three-dimensional scenes visualize planar physics; corridor containment refers to the CG unless full-body clearance is explicitly tested.

Teaching documents and instructional prose are not distributed. Only permitted code and genuine code comments are retained. Historical scenarios keep their recorded settings and results; changing the selected configuration never relabels an older experiment.

The 3 December portable refactor preserves the validated loop signals exactly and integrates emergency arbitration. See [the current architecture and scenario contract](PROJECT/Current%20State/README.md). The project-authored FS_Horacio Live Script is permitted; confidential teaching Live Scripts remain excluded.
