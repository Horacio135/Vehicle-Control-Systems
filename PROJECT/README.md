# Project map

[Objectives and scope](../README.md#objectives-and-scope) · [Development](Development/README.md) · [Current State](Current%20State/README.md) · [Gallery](https://horacio135.github.io/Vehicle-Control-Systems/)

| Area | What to read here |
|---|---|
| [base code](base%20code/README.md) | Completed-code starting point and the original project proposal |
| [Development](Development/README.md) | Dynamics, controllers, sensing/estimation and enabling minor improvements; decisions linked directly to implementation and evidence |
| [Current State](Current%20State/README.md) | Portable FS_Horacio core and its ten block files; scenario input contract |
| [Results](Results/README.md) | Experiment configurations, data, figures and videos grouped by function |
| [Tools](Tools/README.md) | Reproduction, reconstruction, publication checks and technical provenance |

The repository is the project documentation: no parallel Documentation directory is needed. The [chronology](Development/Chronology.md) is a navigation aid; detailed decisions live with their subsystem. Minor improvements are necessary enabling work, not a claim that the vehicle's physics or stability controllers were developed there.

Current State deliberately excludes the local 14-corner scenario, LEEME, JSON records and generated outputs. Its core requires an external scenario; see its README before execution. Runtime output is ignored. Historical results retain their original code/settings, and restoration tools pin their source commits. Teaching documents/prose remain excluded; the sole approved native Live Script is project-authored FS_Horacio.
