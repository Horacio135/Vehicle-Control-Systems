# Archived post-V12 model alternatives

[← Historical plant](../README.md) · [Active package](../../Current%20State/README.md) · [Milestones](../../Documentation/Versions/After_V12/README.md)

These are source snapshots for reviewing equations, not competing default entry points. Do not recursively add these folders to the MATLAB path.

| Folder | Meaning |
|---|---|
| [Pacejka_V1](Pacejka_V1) | Longitudinal wheel rotation in traction and braking |
| [Discarded_Pacejka_V2](Discarded_Pacejka_V2) | Pure lateral and combined-slip extension, rejected configuration |
| [Traction_Only_Before_Ackermann](Traction_Only_Before_Ackermann) | Rear traction MF plus restored historical braking |
| [Before_Ackermann](Before_Ackermann) | Immediate physical snapshot before geometry correction |
| [Before_Sensor_Extension](../../minor%20improvements/Sensing/History/Initial_GPS_IMU) | Original GPS/longitudinal-IMU measurement interface |
| [Before_EKF_Extension](../../minor%20improvements/Estimation/History/Four_State) | Four-state P5 EKF before lateral motion was added |

Original Spanish identifiers/comments and source bytes are retained. Archived alternatives are not silently adapted to the portable core's interfaces. For the pre-portable configuration and shared helpers, use `restaurarLazoReferencia14` from PROJECT/Tools, which restores commit 56c1c75 into a temporary directory. The flat current plant embeds its helpers locally and is not a drop-in source of standalone helper files for historical alternatives.
