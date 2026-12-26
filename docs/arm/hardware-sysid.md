# Arm SysId · operator guide

**Team 8326 · two-stage arm without grabber · one moving joint at a time**

**First deployment is for inspection.** The repository ships with dedicated
mode off and no approved powered profiles. Selecting the mode alone leaves
arm output inhibited. Do not use normal Teleop, steering SysId, `ARM_EXPERIMENT_SIM`
or dashboard goal entries to run this test. No physical sweeps have been
verified by this software change.

## At the driver station

| Control | When | Operator action |
|---|---|---|
| SmartDashboard → Arm SysId → **Select Elbow** or **Select Shoulder** | Disabled | Choose the **moving** joint. Read the required restraint aloud. |
| **Confirm Home and Restraint** | Disabled | Click once after both people check marks, hardware and clearance. This establishes the encoder references. |
| **Start Arm Characterization** | Teleop enabled | Release all Xbox controls first. Click once to arm and hold. A separate Xbox press starts motion. |
| **RB** | Ready | Hold for increasing angle. |
| **LB** | Ready after a valid increasing sweep and return | Hold for decreasing angle. |
| **D-pad ↑** | Endpoint or clean stopped hold | Hold to return home. |
| **Release** the motion button | During motion | Request controlled stop and hold. An early release invalidates that sweep. |
| **B** | Armed | Abort and latch a fault. With valid feedback, power and room, braking and hold continue. |
| **Driver Station Disable / emergency stop** | Danger, unexpected motion or lost control | Stop motor output immediately. Do not wait for B or dashboard updates. |

The Xbox is on **port 0**. Use one motion button at a time. Release fully
between presses. Overlaps can abort the test. No dashboard control initiates
a sweep or return. Treat dashboard access as privileged: restrict the test
network to the operator station and keep everyone clear **before** enabling.

### Stop rules — brief both people first

- Operator: keep the Xbox in hand. Spotter: watch the structure, lock and
  clearance directly, with immediate access to Driver Station disable and
  emergency stop. Either person can call **STOP**. Keep the entire swept
  volume clear, including possible falls and deflection. Never catch an arm.
- Stop for flexing wood, rattling, slipping restraints, a changed home mark,
  motion in the wrong direction, a frozen dashboard clock, a lost controller,
  unexpected current, or any doubtful reading. Use emergency stop for danger.
  Releasing a bumper is a software request. Disable removes powered holding.
- **20°/s speed and 36°/s² acceleration are absolute ceilings**, including
  starts and stops. The displayed acceleration is estimated from velocity
  samples. A brief peak can occur between them. Never increase limits to get
  a fit. A missed speed is a valid reason to finish the session.
- Brake mode on all six controllers has held near home with power present
  in team experience. A falling arm can still move with brake configured,
  especially away from home or on power loss. Keep independent mechanical
  protection in place. Never touch the mechanism to change a restraint or
  adjust support while energized.

## 1. Before bringing up the robot

Print a fresh copy per fixture. Record date, operators, robot revision,
fixture ID, authorization record and session folder.

- [ ] Secure chassis, exclude bystanders, verify disconnect access and agree
      on stop callouts. Only the two operators remain at the controls.
- [ ] With energy isolated and both links supported, inspect fasteners, wooden
      plates, gearboxes, fixture and independent protection. Verify no grabber.
      Verify motor/controller type, gearing, wiring and CAN IDs: shoulder
      4/5/6, elbow 7/8/9. Resolve any difference from the actual build first.
- [ ] Place shoulder straight up at **90° from horizontal** and elbow folded
      at **180° relative to the first link**. Use physical marks. Relative
      encoders cannot identify the absolute home pose after restart.
- [ ] Fit the restraint in the table. Verify clearance to **both swerve
      modules**, chassis, cables and fixtures, including drift, flex and
      stopping travel. No loose strap or hand-held restraint. Arrange the
      handoff so nobody removes support after power is applied.

| Order | Moving | Mechanically restrain | RB / LB endpoints | Outer test envelope |
|---|---|---|---|---|
| 1 | Elbow | Shoulder at 90° to frame | 210° / 150° | 135°–225° |
| 2 | Shoulder | Elbow at 180° to link 1 | 110° / 70° | 60°–120° |

These are the paths the software requests. If the complete path and braking
reserve have not been checked on this build, do not authorize it. Mechanical
limits of 25°–145° shoulder and −180°–540° elbow do not establish clearance.

## 2. Inspection and setup

1. In this worktree set `ArmConstants.kHardwareSysId = True` in
   [`constants.py`](../../constants.py). Leave `ARM_EXPERIMENT_SIM` unset.
   Review the change before deployment. Use the team's normal disabled
   deployment procedure from the worktree root, with the robot environment
   active (`python -m robotpy deploy`). The team performs this step.
2. Keep Driver Station **disabled**, attach the port 0 Xbox and load
   [`elastic-layout.json`](../../elastic-layout.json) in Elastic. Open
   **Arm SysId**. Check that the clock advances. Ordinary drive, auto, grabber,
   tuning and remote debug must be unavailable. If normal bindings are active,
   **stop**. Recheck the deployed branch and mode.
3. Read the selected joint and visible physical restraint together. Click
   **Select Elbow** first. Wait for at least one second of stillness. Angles
   are raw joint-equivalent readings before confirmation. Watch for changes
   and compare the physical marks; never try to fix a mismatch by re-zeroing.
4. Spotter: “Home marks aligned, [joint] secured, area clear.” Operator:
   repeat the moving joint and click **Confirm Home and Restraint** once.
   Check 90°/180° readback and no drift for another full second. Both
   velocities must stay within ±0.05°/s and position changes within ±0.5°.
   Selection changes cancel confirmation. A setup button clicked too early
   is discarded. Wait for **Next** before pressing again.
5. **If Mode is INHIBITED, stop here.** `No qualified hardware profile`
   is the expected first-run result. No sweeps or powered test logs are
   available. Record raw readings, firmware and any blockers for the controls
   lead. Stay disabled. Simulation always inhibits powered hardware mode.

## 3. Authorization — controls lead

Powered runs require a separate review for each fixture. The code does
not sense the physical lock or verify a person's evidence. Keep the
`PROFILES` mapping in [`subsystems/arm_hardware.py`](../../subsystems/arm_hardware.py)
empty until qualified. Never copy the unit test fixtures or simulation
coefficients into it. There is no runtime authorization switch.

- [ ] Supply a frozen `HardwareProfile` keyed by the moving joint (`elbow`
      or `shoulder`). Record `build`, `fixture`, `protection`, `stopping`,
      `electrical`, `peaks`, `timing` as traceable references to reviewed
      evidence, and the exact `firmware` string for all six devices.
- [ ] Validate the actual restraint and independent arrest under load, including
      disable and loss of power. Verify encoder and applied-voltage signs
      against increasing physical angle on all motors. This implementation
      requires all three controllers per joint to agree without inversion.
      Verify current limit `current_a` per controller (same across profiles),
      `min_bus_v`, `voltage_v`, `slew_vps` and `agreement_v` for motor-to-motor
      and prior-command agreement. A software ceiling is not a suggested setting.
- [ ] Verify sensor resolution `resolution_rps` (rad/s), CAN loading, frame
      updates and timeout behavior, filtering and measurement latency. The
      adapter requests 5 ms frames, checks each getter and budgets 11 ms for
      status timeout plus the batch read and measured `extra_age_s`. Confirm
      this is an upper bound on the actual build. It is **not** a device
      timestamp. Inadequate resolution or timing evidence blocks commissioning.
- [ ] Supply validated `kp`, `kv`, `ka`, `kg` in volts per radian, rad/s,
      rad/s² and unit cosine respectively, and `accel` in rad/s² for the
      shaped trajectory and braking reference. Verify braking over the full
      path with worst-case `delay_s` and `uncertainty_rad`. Independently
      bound peak speed and acceleration, including fault stops. The 20 ms
      loop and existing relative encoders alone cannot establish this.
      Use prior independent qualification or arrange supervised engineering
      validation with adequate instrumentation and protection. Do not use
      an unqualified powered sweep to prove its own prerequisites.
- [ ] Review and redeploy the qualified build. Repeat inspection. Revoke
      profiles after changes to hardware, load, restraints, firmware,
      control or timing, or after unexplained motion or a safety breach.

## 4. Powered runs — qualified fixture only

1. Confirm **Recording** is `Recording`, **Fault** is `None`, clock is live,
   and **Blockers** reads `Clear`. Spotter confirms clearance. Enable **Teleop**
   with hands off all Xbox buttons. Wait another full second; if either
   joint moves, disable and inspect. Click **Start Arm Characterization**.
   Check **ARMED**, **ready** and **5 deg/s**. This can apply holding torque.
2. Hold **RB** through `outbound`, `settling` and `holding`. At
   `endpoint_hold`, release RB. Check the measured angle, passive drift,
   stopping margin, estimated peaks and fault indication. Allow the
   mechanism to come fully to rest.
3. Hold **D-pad ↑** until `ready`. Release completely. Never force a
   return after a fault, disable or loss of power.
4. If **Next** calls for LB, repeat steps 2–3 with **LB** and a separate
   return. The next speed is offered only after both directions and their
   returns pass. Repeat at **10**, then **15°/s** as offered.
   Qualification requires 90–110% of target for at least 100 ms and a
   peak no higher than 110%. A missed speed ends escalation; make only
   the permitted deliberate return. A clean interrupted sweep may also
   allow a separate recovery return from `stopped_hold`.
5. When finished at home, **disable**. Wait for **Recording: Saved** and
   note **Folder** before power-off. A missing closure record invalidates
   analysis. To change fixtures, isolate power, secure both links, change
   the restraint, then start a fresh setup with **Select Shoulder**.

**Fault recovery:** Disable, keep clear and secure the mechanism under
energy isolation. Preserve logs and the first fault. Check the cause with
the controls and mechanical leads. Correct it, requalify where required,
restart and repeat physical confirmation. A latched fault cannot be cleared
by a dashboard click. If the display freezes, use Driver Station directly.
`DISABLE: stop unconfirmed CAN …` means the software could not confirm
one or more controller stop writes. Treat the mechanism as still powered.
Use Driver Station emergency stop for danger and follow the team's emergency
isolation procedure. Never enter the swept area to investigate a live fault.

## 5. Retrieve and check recordings

Copy the entire indicated `/home/lvuser/logs/arm-sysid/<UUID>/` directory
from the roboRIO using the team's file transfer tool. Keep its UUID name,
`session.json` and the matching `elbow.wpilog` or `shoulder.wpilog` together.
Keep original evidence unchanged. From the robot worktree in PowerShell:

```powershell
$session = Read-Host 'Full path to the copied UUID folder'
& D:\Program\Hardware\try-sysid\.venv\Scripts\python.exe tools/arm_hardware_report.py $session
```

Read `report.json` in the printed `analysis-…` subfolder. Each invocation
creates a new folder. Errors mean evidence verification failed. An
`inconclusive` result is not permission to increase effort or edit the log.
Only complete, valid 5 and 15°/s pairs train the model. Both 10°/s runs
are replayed independently. An empty `runs` list is deliberately unusable.
Folded shoulder gravity measures **kG1 − kG2**. No results are installed
automatically. See [simulation results](trajectory-results.md) for expected
coverage limitations.

**Restoration:** While disabled, secure the arm, isolate power and remove
fixtures under supervision. Set `kHardwareSysId` back to `False`, remove
temporary profiles, review the ordinary build and deploy separately. The
ordinary build uses coast mode and includes a test debug agent: review
those settings before returning to normal operation.
