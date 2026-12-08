# Final academic delivery — 8 December 2026

[Project](../../../README.md) · [Final validation](../Complete%20Loop/Final_14_2026_12_08/README.md) · [Play the final video](https://horacio135.github.io/Vehicle-Control-Systems/#final-validation)

The project is complete within its stated academic simulation scope. The final implementation is the published Current State; no dynamics/controller retuning was performed to package the delivery.

| Deliverable | Content |
|---|---|
| [Technical report (PDF)](Project_Report.pdf) | Final 92-page Spanish report: mathematical development, design decisions, alternatives, final ABS/TC/ESC laws, auxiliary improvements, results and limitations. Includes the final 14-corner acceptance run. |
| [Editable LaTeX source](Report_LaTeX_Sources.zip) | Complete compilation source, figures, fonts and bibliography; XeLaTeX or Tectonic. |
| [Defence presentation (PowerPoint)](Project_Defence.pptx) | Latest 38-slide Spanish presentation, 10 embedded MP4 recordings, at most one MP4 per slide, videos before separate static charts. Includes the latest ABS crop: X=[0,30] m, Y=[-10,15] m. Four GIFs are embedded; external introductory GIF sources are credited in the slides/notes. |
| [Integrity manifest](SHA256.json) | SHA-256 checksums of the three submission artifacts. |

Download the PPTX and use desktop PowerPoint in Slide Show mode; click an embedded video to play/pause. The standalone validation video is available directly in the gallery. The PDF and presentation intentionally remain Spanish for the course defence; repository navigation and technical documentation are English, while MATLAB variable names/comments remain Spanish.

The cover says **Proyecto final de Sistemas de Control de Vehículos**, with the title **Desarrollo de un sistema de control de estabilidad para un vehículo de competición Fórmula Student**. Author/tutor/degree fields are omitted as explicitly requested, rather than left as draft placeholders. This is the course-project submission, not a claim of completing a formal degree-dissertation deposit.

## Completion and evidence boundary

The final 14-corner run uses sensors, estimator, ABS, TC and ESC V3 with the frozen Q/R defaults and seed 1. It finishes in 47.530 s, maximum lateral CG error 0.489 m, no CG samples outside the corridor and position-estimation RMSE 0.197 m. The 33-corner result still has brief excursions. Experimental calibration, multiseed robustness, full-body cone clearance and guaranteed stability are future research, not demonstrated claims.

The public FS_Horacio core still takes an externally supplied scenario. The local circuit Live Script remains excluded under the publication decision; saved validation geometry, history and metrics are provided for audit/replay. No confidential teaching Live Script is distributed in this package.

Repository/source/link/gallery checks and byte-identical historical reconstruction are run by `python PROJECT/Tools/verify_project.py`; final delivery hashes and media structure by `python PROJECT/Tools/verify_final_delivery.py`. These are packaging/evidence checks, not a new experimental or MATLAB-runtime validation campaign.
