# Portable architecture — 3 December 2026

Current State is now the flat VersionFinal_V1 vehicle core: FS_Horacio.mlx and ten block m files. Geometry, speed planning and animation for the 14-corner test belong to its external scenario, which is deliberately not uploaded. Local results, LEEME and JSON files are also excluded. The README documents the public input contract.

The first portable organization reproduced all 29 prior history fields exactly; the subsequent external-scenario separation reproduced all 30 fields (including emergency activation) exactly, with zero difference and the same 47.168 s lap. Controller/plant equations and calibration were preserved. Emergency is now routed through the common coordinator and final ABS; the no-obstacle lap leaves it inactive. Its 150-step synthetic regression matched the preceding emergency coordinator exactly, including latch persistence.

Core depth is FS → major block → subblock. Local helper functions are internal to their owning file; a caller scenario is outside this core depth. The coordinator, rather than ESC itself, calls ABS once after combining braking requests. The physical block keeps the z,u,p,dt → z_next,tele contract.

The previous runnable 14-corner package remains recoverable at commit `56c1c752950ceb414cd42f2c798f8dbec8c28c5f`. Reproduction tools pin that package instead of pretending the newly published core includes the excluded route. Existing gallery videos keep their recorded versions; no new video is published by this change.

The one native Live Script now allowed is project-authored FS_Horacio, imported byte-for-byte from VersionFinal_V1. Its digest and extracted text are checked by the source-publication policy. Teacher documents, disguised exercise prose and other native Live Scripts remain forbidden. This narrow exception does not restore any removed teaching document.
