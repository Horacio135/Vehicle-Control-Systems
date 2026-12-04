# Provenance and retired copies

[Development](../../Development/README.md) · [Reproduction tools](../README.md)

Files in Before_Reorganization, Initial_Extraction and Checks_Before_Reorganization are historical records from the clean source revision f6297ceb581373dfe2cbe942dca34fd9cf5a44ac. Their paths and hashes describe that snapshot, not the latest Current State. [index.json](index.json) maps each record to its historical Git path.

[Retired packages](retired_source_packages.json) lists obsolete complete source copies removed from the working tree. [Deduplication](deduplication.json) records exact-content aliases and source files recoverable from Git. Each experiment retains its own metadata even if identical serialized telemetry is stored only once.

Current verification is performed by Tools/verify_project.py. Historical reports are evidence of the checks performed then, not automatically refreshed claims about a later package.

[4 December layout map](Layout_2026_12_04.json) records the current path migration. Two exact duplicate extraction checks are kept once in their integration result directory; the live index points there, while their original Git paths remain recorded. Frozen manifest contents are unchanged.
