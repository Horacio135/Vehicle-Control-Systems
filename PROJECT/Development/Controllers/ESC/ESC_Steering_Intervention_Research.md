# Decision record: steering intervention for stability control

Recorded: 29 November 2026. Status: research and proposed design direction; not implemented or validated. Publication: retain locally for a later GitHub README/documentation update.

## Project decision and scope

The intended priority is to attempt vehicle stabilization through corrective front steering, using selective wheel braking when steering authority is insufficient. This is a project design choice supported by related experimental and production examples; it is not claimed to reproduce a proprietary Bosch, Lexus or other manufacturer algorithm.

The immediate research question is **when to intervene in steering**, rather than the final steering feedback law. Pure Pursuit remains the nominal path-following controller. A proposed supervisory stabilizer would modify its demand when necessary for stability. No controller, estimator, sensor, plant or Q configuration was changed by this research.

## Sources and their decision relevance

### 1. Stanford: shared control with safe driving envelopes

- Author: Stephen Erlien.
- Title: *Shared Vehicle Control Using Safe Driving Envelopes for Obstacle Avoidance and Stability*.
- Date: March 2015.
- Primary source: https://ddl.stanford.edu/publications/thesis/shared-vehicle-control-using-safe-driving-envelopes-obstacle-avoidance-and
- Evidence: the thesis describes predictive assessment of whether nominal driver commands permit a safe trajectory within handling and environmental envelopes. Intervention seeks to preserve nominal commands whenever feasible. The approach was experimentally evaluated with human drivers on a vehicle in low-friction conditions.
- Decision relevance: use predicted feasibility, rather than path error alone, to decide when nominal steering needs intervention. Consider both stability and available road space.
- Limit: this shared-control architecture does not establish our future controller gains or prove that a strict steering-first policy is optimal in every manoeuvre.

### 2. Stanford: autonomous path tracking with stability and environmental constraints

- Authors: Matthew Brown, Joseph Funke, Stephen Erlien and J. Christian Gerdes.
- Title: *Safe Driving Envelopes for Path Tracking in Autonomous Vehicles*.
- Publication: *Control Engineering Practice*, 2016; author-hosted preprint dated 20 April 2016.
- Primary source PDF: https://ddl.stanford.edu/sites/g/files/sbiybj25996/files/media/file/brown_safe_driving_envelopes_2016_0.pdf
- Publication page: https://ddl.stanford.edu/publications/journal/safe-driving-envelopes-path-tracking-autonomous-vehicles
- Relevant passages: abstract and introduction; vehicle/tyre model and safe-envelope formulation.
- Evidence: MPC combines desired-path tracking with stability and obstacle-avoidance envelopes, allowing limited deviations from the nominal path to avoid loss of control or collision. The controller was implemented on an experimental vehicle.
- Decision relevance: stabilizing yaw alone is insufficient if the recovery leaves the road. A steering correction must be assessed against tyre authority and environmental boundaries as well as trajectory objectives.
- Limit: an experimental controller with its own models and assumptions is not validation of our current four-wheel model or original-Q estimator.

### 3. Lexus: production VDIM and active steering

- Organization: Lexus UK.
- Title: *The New Lexus GS 450h*, first-generation UK launch press pack, May 2006.
- Primary source PDF: https://media.lexus.co.uk/wp-content/uploads/sites/3/pdf/GS-450h-1st-gen-press-pack.pdf
- Relevant location: VDIM discussion, PDF pages 26–29, particularly the oversteer and understeer examples.
- Evidence: the documented oversteer strategy introduces a countersteer correction through VGRS at the onset of oversteer, then commands braking and hybrid torque control if oversteer persists. The document also describes restricting excessive steering to retain front-wheel grip in understeer.
- Decision relevance: a production precedent exists for early corrective steering supported by braking/powertrain actions. More steering is not always the appropriate response to understeer.
- Limit: this is a driver-assistance/stability system, not an autonomous path tracker. The sequence described for oversteer is not a universal direction-first rule for all operating conditions. Public press material does not disclose the complete trigger logic, gains or calibration. Do not adopt the document's stated steering authority as a calibrated value for our vehicle.

### 4. Autoware: practical autonomous steering control

- Organization: Autoware Foundation.
- Title: *MPC Lateral Controller*, Autoware Universe documentation.
- Primary source: https://autowarefoundation.github.io/autoware_universe/latest/control/autoware_mpc_lateral_controller/
- Documentation consulted: 29 November 2026. The `latest` page can change.
- Relevant sections: Design, Filtering, Vehicle Model, Lowpass Filter for Noise Reduction, and How to tune MPC parameters.
- Evidence: the controller generates steering angle/rate commands, considers steering delay and dynamics, filters feedback/output signals, and supports steering-rate limits dependent on velocity and curvature. The documentation warns about degraded performance from inaccurate input signals.
- Decision relevance: intervention and release should account for actuator limits, delay, noise and reliable state feedback. Avoid directly converting a fluctuating estimated state into abrupt steering commands.
- Limit: this is primarily path-tracking documentation, not evidence that this controller implements our proposed ESC supervisor. Default filter or actuator parameters are not transferable calibrations.

### 5. Bosch: coordinated motion control

- Organization: Bosch Mobility.
- Title: *Vehicle Motion Management*.
- Primary source: https://www.bosch-mobility.com/en/solutions/software/vehicle-motion-management/
- Evidence: Bosch describes integrated control of braking, steering, powertrain and suspension, with anticipatory vehicle-dynamics functions.
- Decision relevance: coordinate actuator requests through a common supervisor rather than adding mutually conflicting steering and brake corrections.
- Limit: the public overview does not disclose a steering intervention threshold, an explicit steering-first hierarchy, or a reproducible control law. It cannot support a claim that our proposed hierarchy is Bosch's implementation.

## Implications for a future policy — not yet implemented

1. Distinguish nominal path tracking from stability intervention.
2. Assess yaw-rate error, sideslip and its evolution, rear-axle slip, front lateral authority, available road space, and steering angle/rate limits. These are candidate project signals, not a universal manufacturer sensor list.
3. Prefer minimum necessary correction when the nominal demand predicts unsafe motion.
4. Give steering priority when an admissible steering action can maintain or restore a safe evolution.
5. Escalate to selective braking when steering cannot achieve that result within tyre, actuator and environmental constraints. Priority should not mean waiting an arbitrary interval for an actual failed recovery.
6. Address noisy state estimates through an explicit intervention/release design. Thresholds, persistence, hysteresis, uncertainty handling and prediction horizon remain to be designed and tested; no numerical calibration is justified by these sources alone.
7. Preserve a nominal reference independent of the corrective steering action so that the stabilizer does not redefine its own target through its intervention. This is a project architecture consideration requiring validation.

## Claims to avoid in the future README

- Do not present all steering control as stability control: autonomous path tracking and active stabilization have different objectives.
- Do not describe the production Lexus example as an autonomous-driving experiment.
- Do not claim that Bosch or all manufacturers prioritize steering before braking in every situation.
- Do not claim that steering can recover any state, create additional adhesion, or compensate for arbitrarily poor state estimation.
- Do not describe the future policy as implemented, calibrated or validated until separate tests establish those results.

## Draft README paragraph

> We are investigating a stability supervisor that corrects the nominal Pure Pursuit steering demand before requesting additional selective braking when steering authority is insufficient. The intervention concept is informed by Stanford's experimentally evaluated safe-driving-envelope controllers and the production Lexus VDIM example of early countersteering supported by braking and powertrain control. Autonomous steering documentation from Autoware motivates explicit treatment of actuator delay, steering-rate limits and noisy feedback. This is a proposed project policy, not a reproduction of a proprietary production controller; its trigger logic, arbitration and calibration remain to be validated.

Use the numbered primary-source links above beside the corresponding claims when incorporating this paragraph into repository documentation.
