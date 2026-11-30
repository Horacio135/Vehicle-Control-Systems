# Project

[Repository](../README.md) · [Current package](Current%20State/README.md) · [Gallery](https://horacio135.github.io/Vehicle-Control-Systems/)

The project develops a four-wheel vehicle plant, trajectory and speed planning, noisy measurements, state estimation and coordinated force-based ABS/TC/ESC. The published 33-corner complete loop finishes in 191.074 s with 0.505 m maximum actual path error and 0.154 m position-estimation RMSE. Each result retains its own model and covariance settings.

## Find the implementation and evidence

| Directory | Purpose |
|---|---|
| [Current State](Current%20State/README.md) | Current callable blocks and complete-loop MATLAB entry points |
| [base code](base%20code) | Completed coursework code only |
| [minor improvements](minor%20improvements/README.md) | Auxiliary project improvements outside the main plant and ABS/TC/ESC development |
| [Dynamic Model](Dynamic%20Model/README.md) | V1–V8 additions, reconstruction launchers and later archived physical alternatives |
| [Hybrid Tests](Hybrid%20Tests/README.md) | Tracking, planning and V8–V12 stress-test additions |
| [Results](Results/README.md) | Recorded videos, plots, numerical histories and comparisons |
| [Documentation](Documentation/README.md) | Theory, design decisions, version chronology and limitations |
| [Tools](Tools/README.md) | Historical reconstruction, reproduction and publication checks |

[Blocks](Blocks/README.md) and [Modular Architecture](Modular%20Architecture/README.md) are earlier extraction snapshots; they are not alternative current entry points.

## Run a scenario

From the repository root in MATLAB R2026a:

```matlab
% Complete estimated loop with ABS, TC and ESC, 33 corners.
run(fullfile('PROJECT','Current State','Ensayos_circuito_extremo', ...
    'Lazo_completo_sensores_estimador','Ejecutar_lazo_completo_33.m'));

% Separate perfect-state moose manoeuvre with selective-braking ESC.
run(fullfile('PROJECT','Current State','Ensayos_ESC','Ejecutar_alce_ESC.m'));
```

The [14-corner comparison](Current%20State/README.md) remains available as `Current State/Integracion_estado_actual.m`. Use `.m` entry points; the repository no longer distributes native MATLAB scripts. Historical versions use reconstruction launchers and require their recorded configuration, not the current controller settings.

## Architecture and scope

```mermaid
flowchart LR
    F[Four-wheel plant] --> S[Noisy sensors]
    S --> E[State estimator]
    E --> C[Planning and control]
    C --> A[TC ESC and final ABS]
    A --> F
    F --> V[Truth-based evaluation]
```

The plant interface is `[z_next,tele]=pasoDinamicoSoloTraccion(z,u,p,dt)`, with `u=[FxDI;FxDD;FxTI;FxTD;delta]`. Mixed traction/braking handling depends on the recorded version. Internal tyre memories are not sensor measurements. The physics is planar even in 3D recordings.

The [V1–V12 history](Documentation/Versions/README.md) separates project additions from the shared P2 source. The [academic-foundations section](Tools/README.md#source-only-publication) describes the teaching exercises without redistributing their documents. [Results](Results/README.md) distinguish successful laps, departures and unvalidated assumptions; a completed lap is not proof of full-body cone clearance or experimental fidelity.
