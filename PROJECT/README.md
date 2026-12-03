# Vehicle Control Systems — project map

[Repository](../README.md) · [Run the selected system](Current%20State/README.md) · [Video gallery](https://horacio135.github.io/Vehicle-Control-Systems/)

The project is organized by responsibility. The selected reference is the 14-corner complete loop with steering-priority ESC, ABS and TC, reduced Q and `R = diag([1 1].^2)`. It completes in **47.168 s**, with **0.360 m** maximum actual path error and **0.118 m** position-estimation RMSE. It is a validated simulation configuration, not a frozen final release or experimental vehicle validation.

| Area | What belongs here |
|---|---|
| [base code](base%20code/README.md) | The completed-code starting point; no teaching prose or native documents |
| [Dynamic Model](Dynamic%20Model/README.md) | Physical-model development, theory, historical stages and physical alternatives |
| [Controller Development](Controller%20Development/README.md) | ABS, TC, ESC and emergency development, tests and experimental candidates |
| [minor improvements](minor%20improvements/README.md) | Speed planning, tracking calibration, sensing, estimation, scenario construction and visualization |
| [Results](Results/README.md) | Recorded evidence for every stage, with each run's own configuration |
| [Current State](Current%20State/README.md) | One canonical executable reference; the eventual final system will be frozen here |
| [Documentation](Documentation/README.md) | Cross-project methodology, chronology, provenance and academic-delivery status |
| [Tools](Tools/README.md) | Reproduction, historical reconstruction, rendering and publication checks |

Earlier `Archive`, `Blocks`, `Modular Architecture` and `Hybrid Tests` directories have been absorbed into these areas. Exact copies are stored once. Obsolete complete source packages are retrieved from a clean Git revision when needed, preserving history without presenting several competing current packages.

```matlab
% Supply escenario.pista, escenario.perfil and escenario.opciones first.
run(fullfile('PROJECT','Current State','FS_Horacio.mlx'));
```

MATLAB R2026a was used. Runtime outputs go to the ignored `Current State/Resultados` directory; published Results remain recorded evidence. Do not recursively add all historical or experimental folders to the MATLAB path.

Documentation is English; MATLAB source retains its existing identifiers and comments. Confidential teaching `.mlx` files and prose disguised as MATLAB comments are excluded. Original code-cell comments are allowed. [Publication checks](Tools/README.md).

The 3 December portable refactor preserves the validated loop signals exactly and integrates emergency arbitration. See [the current architecture and scenario contract](Current%20State/README.md). The project-authored FS_Horacio Live Script is permitted; confidential teaching Live Scripts remain excluded.
