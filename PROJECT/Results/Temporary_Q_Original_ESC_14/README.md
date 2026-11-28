# Temporary original-Q 14-corner trial

Temporary gallery access requested for reviewing the saved 2D recording. The same physical/control blocks and sensor noise are retained. Original P5 Q is `diag([.02 .02 .005 .10].^2)`; the current estimator adds the existing `vy` variance `.10^2`. This override applies only to this trial, not to the selected global configuration.

The complete sensing/EKF loop with ABS/TC/ESC completes in 348.652 s. Maximum actual speed is only 4.109 m/s despite a 35 m/s reference cap; ESC intervention occupies 76.235% of the run. Maximum actual centreline error is 1.008 m, position-estimation RMSE 0.360 m. Seed is 1. The observation horizon was extended from 180 to 600 s to observe completion, without adjusting the requested speed or controller gains. There is no automatic driver recovery.

The blue car is actual, and the orange dotted outline is its estimated pose. Playback is ×4 with the physical clock visible; 20 fps. Finishing this slowly does not demonstrate acceptable high-speed operation with original Q. This is exploratory access media, separate from the official selected 33-corner result. Core code is not changed by this publication.

No automatic removal date is set. To remove the temporary entry, remove `video-30` from both catalogues and this folder; the temporary section can be removed when empty.
