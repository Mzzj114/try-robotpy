# Dedicated arm SysId on the robot

**Approved with SmartDashboard setup · 2026-12-25 · Team 8326 · `arm-trajectory-design`**

## Purpose and scope

Give the operator and spotter a repeatable way to characterize the actual
two-stage arm without a grabber. Deliver a dedicated robot mode, Xbox controls,
an Elastic tab, hardware recordings, offline run selection and an operator
guide in `docs/arm/`. Keep the branch and evidence local. The team handles
deployment and physical commissioning. Design approval authorizes software
work only.

Preserve the [simulation experiment](2026-12-25-arm-trajectory-sysid-design.md),
ordinary robot behavior and both existing dashboard goal inputs. No changes
to `try-sysid`, production gains, additional lock poses, simultaneous joint
motion or open-loop voltage steps. The [simulation results](../../arm/trajectory-results.md)
show why a complete fit may be unavailable. Protect the wooden plates even
when this means collecting no usable data.

## Approaches

The team chose a **dedicated startup mode**. Selecting it in `constants.py`
before deployment lets us reuse the arm, trajectory and logging code while
isolating all other commands. Changing modes requires a restart with a new
configuration. A dashboard switch would permit an accidental live change.
A separate robot program would duplicate configuration and safety logic.

The following controls, commissioning checks and file conventions are proposed
implementation choices. The team specified brake mode and has only the built-in
motor relative encoders.

## Startup and authorization

- Ship with hardware characterization off. Keep the existing automated
  simulation flag separate. Reject conflicting settings. When selected,
  initialize the arm and local controller only; inhibit drive, autos, normal
  arm bindings, tuning, grabber CAN 10 and remote debug execution. A failed
  startup stays inhibited. Never fall back to ordinary operation on a fault.
- Configure **brake** on all six arm controllers (shoulder 4–6, elbow 7–9)
  in this mode. Check configuration, device health, direction, current limits
  and reset status. Inhibit output on missing devices or failed checks.
  Verify the installed motor/controller combination and 60:1 gearing against
  the actual build before relying on conversions.
- First deployment supports **inspection with motor outputs inhibited**.
  Use a separate, per-fixture hardware configuration reviewed offline before
  enabling powered trials. Ship it unqualified. Require explicit evidence of
  the checks below and validated numeric limits; no dashboard override,
  guessed values, or single button to waive missing checks. Show each blocker.
  The code must include the full powered path and tests using simulated I/O.
- The team must verify both fixtures, the moving link's independent physical
  protection and clearance through stopping travel, including deflection and
  both swerve modules. Check loaded drift and behavior on disable and power
  loss with the mechanism independently secured. Brake mode resists motion;
  it cannot guarantee a static hold. Never rely on a person catching the arm.
- Require verified home marks, motor and encoder signs, electrical limits,
  calibrated effort and slew bounds, stopping distance and delay under load.
  Require evidence that peak speed and acceleration are bounded, including
  startup, reversal, release and faults. The relative encoders and a 20 ms
  loop alone cannot certify between-sample peaks. Record the team's independent
  qualification method. Use prior independent verification of the specific
  hardware, load and operating envelope as the commissioning prerequisite.
  Invalidate that evidence after a change to the mechanism, restraints,
  controller behavior, firmware, limits or timing. Per-run logs report only
  sampled estimates. If evidence or sensor freshness is unavailable, keep
  powered runs blocked. Distinguish manual attestations from sensor checks.
  Do not perform unqualified powered sweeps to establish these prerequisites.

## Operator workflow

The guide will include a printable checklist, control map, two-person
callouts, stop criteria, fault recovery, log retrieval and analysis. The
spotter has immediate access to Driver Station disable/emergency stop.
Establish an exclusion area and secure the chassis. Isolate energy and
support both links before touching the mechanism or changing fixtures.

| Active joint | Restrain at home | Increasing / decreasing targets | Outer test envelope |
|---|---|---|---|
| Elbow first | Shoulder at 90° to frame | 210° / 150° | 135°–225° |
| Shoulder second | Relative elbow at 180° to link 1 | 110° / 70° | 60°–120° |

These are upper bounds from simulation. Use only verified hardware travel
inside them, including stopping reserve. Also enforce the mechanical limits
in `ArmConstants` (shoulder 25°–145°, elbow −180°–540°). Positive angles
follow increasing joint encoder readings. Check home physically at **90°,
180°** before referencing the relative encoders. An initialized value on
the dashboard provides no independent home confirmation.

The team reports that with brake mode configured and robot power present,
the moving joint stays near home even while disabled. Use that observation
only for the near-home handoff. Arrange the setup so no one has to touch
the arm or remove support after power is applied. Keep independent protection
in place throughout. While disabled and before referencing, verify brake
configuration and observe raw encoder changes against the physical marks.
Refuse confirmation if the joint is moving or the marks no longer align.
Recheck after referencing and across Teleop enable with zero commanded
output. Require fresh samples on both joints within the 0.05°/s start
limit for at least one continuous second at each handoff, with no
displacement beyond the verified home tolerance (at most 0.5°). Before arming,
invalidate confirmation on movement outside those bounds, loss of feedback or reset.
Never zero out observed drift. If the mechanism cannot remain at home, stop
and secure it under energy isolation before revisiting the setup. This
observation does not establish behavior away from home or with power lost.

| Control | Action in dedicated mode |
|---|---|
| Disabled, SmartDashboard Select Elbow / Select Shoulder | Select the moving joint and show which joint to restrain. |
| Disabled, SmartDashboard Confirm Home and Restraint | Confirm physical home and fixture after operator/spotter check. Establish relative references and verify readback. |
| Enabled Teleop, SmartDashboard Start Arm Characterization | Arm after releasing all Xbox controls and passing checks. No sweep starts. |
| Hold right / left bumper | Increasing / decreasing outbound sweep respectively. |
| Hold D-pad up | Deliberate return home when allowed. |
| B | Latch abort. Brake and hold only while feedback, margin and power permit. |
| Disable | Suppress output immediately. Invalidate arming and require recovery. |

Require a healthy connected controller, unambiguous inputs and fresh presses.
No held input across enable, reconnect or re-arm may initiate a move. Reject
overlaps. Independently watch controller loss, mode changes and disable.
Block autonomous and Test. Changing selection invalidates confirmation.
Never change a restraint from the controller. After disable, close the run,
preserve its outcome and require a fresh setup at physical home. No automatic
homing, re-zeroing on faults, repeated sweeps or return to a dashboard goal.
After a latched fault require disable, physical inspection, cause correction,
restart, a new log and a new physical confirmation. A safety limit breach,
fixture movement or unexplained behavior also requires requalification.
Ordinary disable alone cannot clear a latched fault.

## Movement and faults

`Arm.periodic()` remains the sole writer. Reuse the shaped reference,
supervisor and progression rules with a separate hardware input adapter.
Freeze the reviewed hardware parameters at session start. Keep restrained
motor commands zero. Monitor both joints and all six devices. Refuse motion
with stale, incoherent or nonfinite samples, encoder reset, unexpected
controller output or motor disagreement. Check drift (<2°), boundaries,
signed stopping margin, tracking, direction, stall, timeout, voltage, current,
log health and actual sampled motion. Fail closed on unknown status.

Actual ceilings are **20°/s and 36°/s²**, including stops. Start only at
≤0.05°/s on both joints with adequate measurement resolution. Derive the
hardware stopping reserve from measured conservative braking, delay and
uncertainty; include sensing, actuation and ramp time. Use hardware-specific
limits no looser than the approved envelope. Never substitute simulator
truth, assumed freshness or zero-filled peak data for measurements.

Hold through the indicated settle and endpoint hold. Release before a new
command. At 5°/s require increasing and decreasing sweeps, each with its
own deliberate return. Require 90–110% speed for ≥100 ms and no peak above
110%. Advance to 10 then 15°/s only after both directions and returns pass
and the operator explicitly requests the next move. A missed speed ends
escalation. Early release invalidates the sweep, requests a controlled stop
and maintains hold. Permit a separate recovery return from a clean stop
only with verified controls and margin. A fault latches the first reason,
invalidates the run and forbids further moves. Use a controlled stop only
with verified authority and safe feedback; otherwise suppress drive and
require independent mechanical protection. A software abort cannot replace
Driver Station disable or emergency stop.

## What the operator sees

Add an `Arm SysId` tab with four momentary setup commands and read-only status to `elastic-layout.json`. Publish status
under `Arm SysId/` at 10 Hz; act on faults in the control loop. Include
heartbeat, mode, selected joint, required lock, manual confirmations,
authorization blockers, allowed next action, log path and recording health.
Show both angles, velocities, **estimated** acceleration, drift, remaining
stopping margin, measured voltage, current, sample age, maximum observed
values and the latched reason. Make a disconnected or stale display clear
in the checklist. Only the four commands accept dashboard requests. Never
accept a sweep, return, fault reset or parameter change from the dashboard.

```text
ARM SYSID   | INSPECTION — OUTPUT INHIBITED | ELBOW
Restrain shoulder at 90°  | Home: unconfirmed | Log: closed
Next: Check physical home | Blocked: stopping evidence missing
             Angle     Speed    Est. accel    Applied V    Current
Shoulder       —         —          —             —           —
Elbow          —         —          —             —           —
Target: —    Drift: —    Stop margin: —    Fault: —
```

## Recordings and offline checks

Use a fresh hardware session ID and a new WPILOG per fixture session.
Record identity, settings, CAN IDs, operator confirmations, timestamps and
sample age, each motor's measured signed applied duty times measured bus
voltage, current, health and reset status. Use the active lead's measured
signed voltage after validating all three agree in joint coordinates.
Record requested effort separately and preserve time alignment and known
latency. A read timestamp alone cannot establish source freshness. Use a
bounded writer with detectable failures and a final closure record; missing
or incomplete logs cannot qualify. Avoid blocking control on disk I/O.

Keep the paired channels in turns and turns/s, including absolute link 2
and diagnostic relative elbow. Distinguish sampled hardware estimates from
simulated substep peaks. Include final leg status and linked returns. Provide
a hardware-specific offline audit and configuration workflow beside the
simulation tooling. Use `source="hardware"`; no synthetic truth checks.
Evaluate each fixture independently. One eligible fixture can be analyzed
without the other. Require all its training and replay legs in one session.
Reject bad timing, gaps, mixed sessions, incomplete returns and faulted or
interrupted legs. Pin accepted run IDs. Use the paired elbow model at 90°
and folded shoulder pivot model (effective gravity **kG1 − kG2**). Reserve
10°/s for independent replay; train only on accepted 5 and 15°/s pairs.
Withhold runnable configurations and gains on incomplete coverage. Preserve
analyzer quality gates and report inconclusive fits honestly.

## Verification and handoff

Test startup isolation, configuration failures, relative home confirmation,
mode and input interlocks, every transition, signed measured voltage,
stale data, loss of controller, reset, disable, power loss, log failures,
release and stop behavior through injected I/O. Test the full offline path
with distinct hardware-format fixtures and malformed logs. Check layout
topics against telemetry and walk the manual through both joint sequences
in simulation. Run the existing RobotPy and offline tests. Document what
still needs physical verification. No deployment or hardware operation by
the coding agent. Module boundaries and test helpers are builder choices.
