# Project map

[Objectives and scope](../README.md#objectives-and-scope) · [Development](Development/README.md#section-1) · [Current State](Current%20State/README.md) · [Gallery](https://horacio135.github.io/Vehicle-Control-Systems/)

| Area | What to read here |

|---|---|

| [base code](base%20code/README.md#section-1) | Completed-code starting point and the original project proposal |

| [Development](Development/README.md#section-1) | Dynamics, controllers, sensing/estimation and enabling minor improvements; decisions linked directly to implementation and evidence |

| [Current State](Current%20State/README.md) | Portable FS_Horacio core and its ten block files; scenario input contract |

| [Results](Results/README.md) | Experiment configurations, data, figures and videos grouped by function |

| [Tools](Tools/README.md) | Reproduction, reconstruction, publication checks and technical provenance |

The repository is the project documentation: no parallel Documentation directory is needed. The [chronology](Development/Chronology.md) is a navigation aid; detailed decisions live with their subsystem. Minor improvements are necessary enabling work, not a claim that the vehicle's physics or stability controllers were developed there.

Current State deliberately excludes the local 14-corner scenario, LEEME, JSON records and generated outputs. Its core requires an external scenario; see its README before execution. Runtime output is ignored. Historical results retain their original code/settings, and restoration tools pin their source commits. Teaching documents/prose remain excluded; the sole approved native Live Script is project-authored FS_Horacio.

Folder depth is limited to level 3 below PROJECT: for example Development (1) / Controllers (2) / ABS (3). Each topic uses one primary page; historical notes are sections, not README-only subfolders. Nested result cases share a campaign directory and use explicit `case__filename` prefixes, retaining each case's metadata and numerical data.

**Latest experiment:** [ESC V3 activation and motor coordination](Development/Controllers/ESC/README.md#esc-v3-speed-dependent-activation-6-december), with a matched side-by-side 33-corner comparison and consolidated covariance studies. Development records retain the alternatives; Current State contains the final selected V3 implementation.

**Selected reference, 8 December:** ESC V3, speed-dependent activation, motor cut during selective braking, Q sigma `[.02 .02 .0001 .01 .01]` and R sigma `[.85 .85]`. GPS noise and estimator internals are unchanged. [Current configuration](Current%20State/README.md). Previous reference videos retain their original code and settings.

**Project completed, 8 December 2026:** [final validation](Results/Complete%20Loop/Final_14_2026_12_08/README.md) and [submission documents](Results/Final_Delivery/README.md). Historical experiments remain evidence, not outstanding work.
