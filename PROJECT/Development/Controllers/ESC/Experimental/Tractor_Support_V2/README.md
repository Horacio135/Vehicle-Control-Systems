# Experimental ESC V2 — tractor support

[ESC development](../../README.md) · [Block verification](Verificacion.json)

Status: implemented and block-verified on 30 November 2026; no complete-lap validation or video. The selected system continues using steering V1.

The nominal motor allocation stays equal. A brake-equivalent subtraction B at one rear wheel leaves positive net traction and creates added yaw moment ΔMz=y·B. The wheel is selected by the required moment sign. Magnitude grows with ESC steering correction, capped by the remaining required moment, 25% of that wheel's traction and 150 N. Initial application/release constants are 40/60 ms, with a 2000 N/s rate limit. These are initial trial values, not identified hardware settings.

The predictor evaluates steering and support together. Net selective braking remains the fallback. Light support does not trigger the coordinator's 50% reduction of the opposite rear wheel. The plant interface represents net force; it does not separately identify simultaneous motor/brake power or brake temperature.

The four implementation files retain their pre-portable dependencies and are not adapted to the new flat Current State. Restore the matching reference package from full Git history. From the repository root in MATLAB:

```matlab
addpath(fullfile('PROJECT','Tools'));
reference = restaurarLazoReferencia14;
addpath(fullfile('PROJECT','Controller Development','ESC','Experimental','Tractor_Support_V2'));
Verificar_ESC_apoyo(reference);
```

The verification includes symmetric moment signs in the original plant and preservation of positive net traction. A lap comparison, steering-effort measurements and actual transmitted moment remain necessary before adoption.
