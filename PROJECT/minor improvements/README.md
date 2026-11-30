# Minor improvements and academic foundations

[Repository](../../README.md) · [Project](../README.md) · [Development stages](../Documentation/Versions/README.md)

The four former top-level coursework directories are consolidated here. Only MATLAB code is published: the original teaching Live Scripts, instructional prose, embedded outputs and document layouts are excluded. This relocation does not change the control equations or retrospectively validate an exercise.

## Retained code

| Source | Scope and contribution to the project |
|---|---|
| [P1 longitudinal script](P1_longitudinal_script.m) and [code extracted from its Live Script](P1_longitudinal_live_code.m) | Aerodynamic, rolling and grade resistance; longitudinal integration; PI speed control and stopping scenario. Both historical code forms are retained. |
| [P2 bicycle reference](P2_bicycle_reference.m) | Kinematic and dynamic lateral motion, axle forces, yaw integration and skidpad comparison. This is the single shared code reference used to reconstruct V1–V12. |
| [P3 ACC reference](P3_ACC_reference.m) | Following-distance and relative-speed control, building on longitudinal motion. It is background work, not the project's implemented ESC. |
| [P4 tracking reference](P4_tracking_reference.m) | Pure Pursuit and speed control, providing the starting point for project-specific circuits and planning. |

These are historical source exports. An exercise can depend on its own initialization order or contain unfinished student work; publication is not a claim that every reference runs independently.

## Academic foundations and attribution

The teaching material supplied for Vehicle Control Systems at the University of Málaga provided the starting concepts and exercise framework. P1 introduced longitudinal dynamics and speed regulation; P2 introduced the bicycle model and the comparison with kinematics; P3 introduced adaptive cruise control; P4 introduced trajectory tracking. The later P5 estimation exercise supplied the Kalman-filter and measurement framework used when building the sensor and estimator blocks. P5's original document is not distributed here.

The project subsequently developed wheel-by-wheel forces, shared adhesion limits, load transfer, slip and lock approximations, Ackermann geometry, the selected longitudinal tyre model, speed planning, modular interfaces and coordinated ABS/TC/ESC. The [development history](../Documentation/Versions/README.md) identifies those additions without presenting the teaching baseline as an original project contribution.

Permission to share code does not imply permission to redistribute the original teaching documents or a blanket licence for third-party material. No licence grant is inferred here. The confidential `.mlx` files must remain outside Git, including historical branches.

## Historical versions without duplicated P2 code

Each V1–V12 source entry now has a small MATLAB launcher, a readable `.additions.m` file containing only fragments not shared with P2, and a `.recipe.json` describing how the shared reference and additions fit together. Fragments are for review, not standalone execution.

Running a launcher reconstructs an ignored `*_local.m` file and verifies its SHA-256 before execution. MATLAB restoration uses [reconstruirFuenteHistorica.m](../Tools/reconstruirFuenteHistorica.m); Python users can verify all 25 snapshots without MATLAB:

```bash
python PROJECT/Tools/reconstruct_historical.py --verify-all
```

The reconstruction is byte-identical to the previous code export. It does not recreate the Live Script, its prose, layout or embedded results. Shared references identify inherited statements; unmatched fragments can still contain adaptations of coursework and are not an automatic authorship determination.
