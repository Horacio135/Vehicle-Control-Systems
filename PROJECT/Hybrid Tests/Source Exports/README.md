# Historical source additions

These `.m` entry points are launchers. Each `.additions.m` file contains the corresponding project-specific fragments after removing statements shared with the single P2 code reference. A `.recipe.json` restores the original source locally and verifies its SHA-256 before execution. The fragments are not standalone scripts.

Run an entry point from its own folder. Keep the `*_local.m` reconstruction outside Git; it is ignored automatically. The original teaching Live Scripts, their prose and embedded outputs are not distributed.

See [shared baseline and reconstruction](../../minor%20improvements/README.md) and [tools](../../Tools/README.md). Do not recursively add all historical versions to the MATLAB path.
