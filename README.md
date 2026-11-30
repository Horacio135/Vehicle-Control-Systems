# Vehicle Control Systems

![Four-wheel dynamics, trajectory tracking and stability control](PROJECT/Documentation/assets/project_overview.svg)

![MATLAB R2026a](https://img.shields.io/badge/MATLAB-R2026a-0076A8)
![Complete simulation loop](https://img.shields.io/badge/Project-closed_loop-148F77)

**A Formula Student Driverless simulation with four-wheel dynamics, sensing, estimation and coordinated ABS, traction and stability control.**

[Video gallery](https://horacio135.github.io/Vehicle-Control-Systems/) · [Current source](PROJECT/Current%20State/README.md) · [Theory and decisions](PROJECT/Documentation/README.md) · [Results](PROJECT/Results/README.md)

## Run the project

Clone the repository, open its root in MATLAB, and run the complete 33-corner sensing/EKF/ABS/TC/ESC scenario:

```matlab
run(fullfile('PROJECT','Current State','Ensayos_circuito_extremo', ...
    'Lazo_completo_sensores_estimador','Ejecutar_lazo_completo_33.m'));
```

For the retained 14-corner ABS comparison with TC and estimation in both cases:

```matlab
run(fullfile('PROJECT','Current State','Integracion_estado_actual.m'));
```

MATLAB R2026a was used for verification. Do not recursively add every historical folder to the MATLAB path. [Configuration and limitations](PROJECT/Current%20State/README.md).

## Repository guide

| Area | Contents |
|---|---|
| [PROJECT](PROJECT/README.md) | Current implementation, historical code, results and documentation |
| [Current State](PROJECT/Current%20State/README.md) | Callable plant, sensors, estimator, controllers and simulation entry points |
| [Base code](PROJECT/base%20code) | Completed coursework code, without exercise prose or native documents |
| [Minor improvements](PROJECT/minor%20improvements/README.md) | Auxiliary planning, tracking calibration, sensing, estimation and simulation improvements |
| [Development history](PROJECT/Documentation/Versions/README.md) | V1–V12 contributions and later milestones |
| [Results](PROJECT/Results/README.md) | Videos, figures, telemetry and measured comparisons |
| [Gallery](https://horacio135.github.io/Vehicle-Control-Systems/) | Direct playback of selected official and explicitly temporary recordings |

The former `Base_Model`, `Bicicle_Dynamic_Model`, `ACC controller design` and `Trajectory Tracking` directories are consolidated under `PROJECT/base code`.

## Retained evidence

| Scenario | Lap time | Maximum actual path error |
|---|---:|---:|
| 33 corners, complete sensing/EKF/ABS/TC/ESC loop | 191.074 s | 0.505 m |
| 33 corners, perfect-state reference | 190.006 s | 0.430 m |
| 14 corners, modulated ABS and TC with estimation | 47.294 s | 0.354 m |

The 33-corner estimated case has 0.154 m position-estimation RMSE. These retained campaigns use the selected reduced Q; temporary experimental ESC recordings have their own configurations and are labelled separately. [Evidence and definitions](PROJECT/Results/Extreme_33_Corners/README.md).

## Source publication and scope

Only code is published from the teaching exercises. Original `.mlx` documents, instructional prose, embedded outputs and layouts are excluded. [Source publication policy](PROJECT/Tools/README.md#source-only-publication).

Historical V1–V12 sources no longer repeat the P2 baseline. Shared statements are stored once; each historical source contains its additions and a recipe that reconstructs and hash-checks the complete code locally. [How reconstruction works](PROJECT/Tools/README.md#source-only-publication).

The model is an academic simulation, not experimental validation of a physical car. ABS and TC intentionally use force comparisons. Rear wheel rotation is dynamic during traction; braking retains the documented approximation. Three-dimensional videos visualize planar dynamics. Documentation is in English; MATLAB identifiers and comments retain their existing language.
