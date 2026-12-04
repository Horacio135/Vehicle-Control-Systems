<a id="section-1"></a>

# Provenance and retired copies

[Development](../../Development/README.md#section-1) · [Reproduction tools](../README.md)

Files in Before_Reorganization, Initial_Extraction and Checks_Before_Reorganization are historical records from the clean source revision f6297ceb581373dfe2cbe942dca34fd9cf5a44ac. Their paths and hashes describe that snapshot, not the latest Current State. [index.json](index.json) maps each record to its historical Git path.

[Retired packages](retired_source_packages.json) lists obsolete complete source copies removed from the working tree. [Deduplication](deduplication.json) records exact-content aliases and source files recoverable from Git. Each experiment retains its own metadata even if identical serialized telemetry is stored only once.

Current verification is performed by Tools/verify_project.py. Historical reports are evidence of the checks performed then, not automatically refreshed claims about a later package.

[4 December layout map](Layout_2026_12_04.json) records the current path migration. Two exact duplicate extraction checks are kept once in their integration result directory; the live index points there, while their original Git paths remain recorded. Frozen manifest contents are unchanged.

---

<a id="section-2"></a>

## README structure references

[← Documentation](../../Development/README.md#section-1)

The following public repositories were reviewed on **22 November 2026** for presentation and navigation patterns. They are formatting references, not imported code, physical-model validation or project affiliations.

| Reference | Pattern applied here |

|---|---|

| [F1TENTH Gym](https://github.com/f1tenth/f1tenth_gym/blob/main/README.md) | A short purpose statement, visible development status, direct quick-start steps and a documentation entry point |

| [MathWorks Vehicle Dynamics, 14 DOF](https://github.com/mathworks/Vehicle-Dynamics-14DOF-Simscape-Multibody) | Show the simulation purpose and visual overview before detailed model sections; provide a clear entry file |

| [MathWorks Vehicle Path Tracking with MPC](https://github.com/mathworks/vehicle-model-predictive-control) | Separate workflow, directory map, requirements and execution instructions |

| [CommonRoad IO](https://github.com/CommonRoad/commonroad-io/blob/develop/README.md) | Distinguish reproducibility, tested environment and links to deeper documentation |

The resulting layout uses an original project banner, a small number of factual status badges, quick navigation, requirements, scenario tables, result comparisons and explicit limitations. Detailed derivations and the full history remain in linked subpages rather than overwhelming the repository landing page. No licence, CI-success or physical-validation badge is claimed without supporting evidence.

[Flat layout map](Flat_Layout_2026_12_04.json) records merged pages, artifact-name migrations and explicit names for historical functions. Current State runtime bytes remain unchanged.
