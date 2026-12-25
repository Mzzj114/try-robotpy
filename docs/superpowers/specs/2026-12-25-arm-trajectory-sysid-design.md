# Home-locked arm identification with slow trajectories

**Draft for approval · 2026-12-25** · Robot `4fae4f3` · `try-sysid` `e1ced4e`

## Goal and scope

Measure one joint at a time on the arm **without a grabber**, at speeds
representative of its expected 15°/s operation. The wooden plates make abrupt
loads a concern. Both **20°/s** and **36°/s²** are upper bounds on actual joint
motion, including starts and stops. They are not trajectory targets.

The first deliverable is a simulation-only characterization mode in this
robot project, representative `.wpilog` files and two matching analyzer
configurations. Test whether the motion stays within bounds and whether the
existing analyzer can recover useful coefficients. A documented inability
to do either is a valid experimental result and blocks hardware use.
Keep the real-robot entry point disabled. No deployment, changes to
`try-sysid`, gain replacement, additional lock poses or simultaneous motion.

## Approaches

- WPILib's open-loop ramps and steps are simple to analyze. A voltage step
  can exceed the acceleration limit before the next control tick.
- Adding estimated gravity compensation to those ramps reduces drift but
  leaves the initial acceleration dependent on uncertain friction and load.
- **Chosen: closed-loop, shaped position trajectories.** This allows the
  operator to specify speed and acceleration directly. Tracking errors and
  feedback can bias identification, so validate measured motion and fitted
  gains independently. Keep WPILib's command ownership, hold-to-run controls,
  test boundaries and data logging. Replace its voltage generators.

## Geometry and fixtures

`Arm.getAngles()` returns continuous joint angles: shoulder θ₁ from horizontal,
elbow θ₂ relative to link 1. Both positive directions are increasing encoder
angles. Physical home is **(90°, 180°)**. Lead relative encoders are seeded at
startup; a reading of home alone cannot confirm physical alignment.

| Active joint | Rigidly restrained joint | Mechanical limits of active joint | Proposed test envelope | Proposed outbound targets |
|---|---|---|---|---|
| Elbow first | Shoulder at 90°, supported to frame | −180° to 540° | 135° to 225° | 150°, 210° |
| Shoulder second | Elbow folded at 180°, fastened to link 1 | 25° to 145° | 60° to 120° | 70°, 110° |

Test envelopes and targets are **simulation proposals**. A fixture is a
physical constraint, independent of motor torque. Command zero output to
every restrained motor, read its encoder throughout, and reject a run at
2° of drift or earlier if necessary. A loose tether cannot guarantee a fixed
joint. Changing restraints requires disabling, supporting the arm and
rechecking home. Reserve clearance for the fixture itself.

The collision of concern is link 2 striking a swerve module. For the modeled
link lengths 0.686 m and 0.400 m, tip height above the shoulder pivot is
`L1 sin(θ₁) + L2 sin(θ₁ + θ₂)`. Its minimum over the proposed folded sweep
is 0.248 m; over the upright-shoulder sweep it is 0.286 m. These are
centerline estimates. The second length is provisional. Before hardware
use, check the actual swept volume of the plates, hardware and restraints
against both modules, including drift, deflection and stopping travel.

## Experiment and control

The following operating choices are proposed for simulation:

1. Select the fixed joint while disabled. Verify fixture selection, home,
   encoder signs, fresh samples, logging and a stationary start. Require
   explicit arming and a separate hold-to-run input for each move. Inhibit
   normal arm bindings, dashboard goal/gain changes and drivetrain motion
   during characterization. Keep the existing two dashboard goals intact.
2. From home, move in one direction, settle, and hold. Return to home only
   on a separate deliberate command. Repeat on the other side. Start at
   5°/s; allow 10°/s then 15°/s only after both directions pass at the
   preceding speed. Proposed criterion: complete each commanded sweep and
   its return without a fault or limit violation, with outbound speed within
   10% of target for at least 100 ms and peak speed no higher than 110% of
   target. Log the achieved speeds. If slower ramps prevent reaching a
   target, report that speed as untested and stop escalation for that joint.
   Record stationary holds at the endpoints as gravity diagnostics. Home
   alone has zero ideal gravity torque. Friction can bias a single hold.
3. For each leg use a smooth velocity rise, cruise and mirrored fall to
   zero. One concrete reference is `v(t) = V (1 − cos(πt/T))/2` for the
   rise, with `T ≥ πV/(2A)` and `A = 20°/s²`. Reduce peak speed for short
   legs so the two ramps fit. Use radians internally. No voltage steps.
4. A characterization command requires `Arm` and selects the trajectory.
   `Arm.periodic()` remains the only writer to both motor groups. Track
   the reference directly with position feedback and feedforward; avoid
   double profiling. Freeze gains for a run. Keep the moving joint's actual
   applied voltage distinct from reference and controller terms. Check
   startup, reversal and settling for discontinuities, especially the
   current 0.5 V static feedforward at zero crossings. Do not assume the
   normal controller or its placeholder gains are suitable.
5. On completion or button release, end the identification interval. With
   valid feedback and power, decelerate to rest within the remaining space
   and hold the resulting pose. Never resume a stale dashboard goal or
   automatically return home. Reseed normal profiles and goals from measured
   angles on deliberate exit. A new run requires a new press.

### Independent protection

Check **both** measured angles, speeds, acceleration estimates, fixture
drift, sample age and output limits each control tick. Refuse unsafe starts.
Reserve stopping distance in the direction of travel using a verified
available deceleration, worst-case sensing/actuation delay and uncertainty.
For example, `v²/(2a)` at 15°/s and 20°/s² is 5.625° **before** delay or
jerk allowance. Use the actual stopping profile for the final bound.

Abort on unexpected direction, excessive tracking error, approaching a
boundary without stopping margin, overspeed, excessive acceleration,
fixture movement, saturation, stall, timeout or logging loss. End the run,
record the reason, latch the fault and prevent automatic restart. Use the
controlled stop only while feedback and control authority remain valid.
On disable, invalid sensors or loss of control authority, suppress drive
output and require manual recovery. Neither zero voltage nor a software
hold can secure a falling arm after loss of power. Independent mechanical
protection is mandatory before hardware characterization. The physical
limits still apply during faults. The current simulator freezes on disable;
test output suppression and restart prevention there. Mark unpowered motion
and mechanical arrest **unverified** until modeled or independently tested.

A smooth reference and a 20 ms monitor cannot guarantee a physical peak
acceleration limit. Evaluate simulated peaks at **every physics substep**,
including stops. Check sensor bandwidth and independent protection before
any hardware trial. If the controller cannot meet the limits, stop the
experiment and report the violation; never relax the limits to get a fit.
For scale, the simulated locked-shoulder elbow has a 2.27 ms time constant.
Near home with approximately constant load, a held voltage producing an
initial 36°/s² changes speed by only about 0.082°/s over 20 ms as acceleration
decays. A reference accelerating at 20°/s² asks for 0.40°/s over that interval.
Check the feasibility of the 20 ms output cadence before longer sweeps.

## Logs and analyzer contract

Use one `.wpilog` per fixture, with `target` equal to `shoulder` or `elbow`.
At each control tick record a coherent, timestamped sample of both stages.
Use the analyzer generator's channel conventions:

| Channel (suffix `-{target}`) | Contents |
|---|---|
| `sysid-test-state` | Directional run marker, `none` outside the fitting interval |
| `voltage-shoulder`, `voltage-elbow` | Signed applied volts, including feedback and gravity |
| `position-shoulder`, `velocity-shoulder` | θ₁ and ω₁ in turns and turns/s |
| `position-elbow`, `velocity-elbow` | **Absolute** link 2: θ₁ + θ₂ and ω₁ + ω₂ in turns and turns/s |

Log raw relative elbow measurements, reference position/velocity/acceleration,
active controller outputs, fixture pose, passive drift, profile ID, phase,
sample freshness, stop reason and run validity separately. Use the simulator's
applied input after limiting; hardware would need measured signed controller
output times bus voltage and checks for motor disagreement. Never substitute
requested voltage. Keep raw SI measurements and angle conversions explicit.

`try-sysid` recognizes only the four traditional directional labels. For
compatibility, mark each complete slow outbound sweep `quasistatic-forward`
or `quasistatic-reverse` by travel direction. Record `profile=closed_loop_s_curve`
alongside it. These labels partition data; the voltage is feedback-controlled.
Do not label a smooth sweep as a dynamic step. Write `none` during settling,
holds, returns and fault recovery. Include only reviewed, completed runs by
ID in the analysis configuration. Expect a missing-dynamic-tests warning.

- **Elbow:** `model="arm"`, paired signals, `shoulder_deg=90`. Map the
  shoulder channels to `position`/`velocity`, absolute link 2 channels to
  `link2_position`/`link2_velocity`, and voltage to the elbow. The analyzer
  reconstructs relative motion and uses the absolute angle for gravity.
- **Folded shoulder:** `model="arm"`, `assumption="pivot"`, shoulder channels
  only in the fit. Check the logged relative elbow drift separately. Interpret
  the returned gravity as `kG_folded = kG1 − kG2` since `cos(θ₁ + π) = −cos θ₁`.
  A two-coefficient shoulder fit is unidentifiable. Equal effective joint
  torque per volt would imply `kG2 ≈ kG_elbow` and `kG1 ≈ kG_folded + kG2`.
  Label this as an assumption; retain the measured difference separately.

## Validation and release gates

1. **Fixture physics:** simulate a constraint at the passive coordinate
   using the active row of the mass matrix with passive velocity and
   acceleration zero. Simply removing power lets a free joint move.
   Keep ordinary coupled simulation unchanged outside this mode. Test
   injected drift and unlock faults separately.
2. **Robot behavior:** check both fixtures and directions, release during
   acceleration/cruise/braking, disabled transitions, stale sensors,
   dropped logs, position margins, drift and re-arming. Verify the passive
   stage always gets zero output. Include a deliberate violating case to
   demonstrate the substep check detects peaks hidden between ticks.
3. **Analysis:** inspect recorded units, run boundaries and signs. Train
   only on accepted 5 and 15°/s sweeps. Reserve 10°/s runs for a separate
   offline replay in the robot project's test tooling. `try-sysid` rejects
   `role="validate"` at the same specified training pose. Keep the real
   lock angles and use a separate check for both joints. With the fitted
   gains fixed, initialize from the first measured state and integrate
   with recorded applied voltage. Compare predicted and measured velocities
   after that first sample. Proposed acceptance per direction: RMSE at most
   20% of measured RMS speed. This checks speed generalization at one pose.
   Compare estimates to the constrained simulator: within 5% for kV, 10%
   for local kA and effective gravity, 0.05 V absolute for kS. Check for
   bias across directions, sample delays and feedback settings.
4. **Report limitations:** the existing 50 Hz simulation study found an
   elbow time constant near 2.27 ms. Smoother motion cannot create missing
   sensor bandwidth. Report rejected fits, poor conditioning or unresolved
   transients as inconclusive; withhold derived gains. Do not increase
   excitation, bypass rejection checks or rely on replay error alone.
5. **Hardware remains gated:** require separate approval after verifying
   actual geometry, fixture strength, independent protection, homing,
   measured stopping behavior, observable acceleration and electrical limits.
   Remove or isolate the remote debug console before powered testing.

The builder may choose the simulation controls, controller internals, file
layout and test fixtures. Document simulation-only thresholds for tracking,
freshness, timeout and output protection, and justify them with measured
results. No simulation threshold constitutes permission for hardware use.

## References

- [WPILib: creating an identification routine](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/creating-routine.html)
- [Arm constants](../../../constants.py), [controller](../../../subsystems/arm.py),
  [simulation](../../../physics.py), [home CAD](../../cad/preseason-robot-home-posisiton.png)
- Sibling `try-sysid`: `README.md`, `docs/sysid-idea.md`, `docs/validation.md`,
  `tools/generate_arm.py` and `src/try_sysid/{logs/inventory,models/coordinates,fit/linear}.py`.
