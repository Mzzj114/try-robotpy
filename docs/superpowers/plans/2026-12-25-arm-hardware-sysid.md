# Dedicated arm SysId implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans for native implementation. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement inspection and qualified hardware characterization with SmartDashboard setup, Xbox motion and audited logs.

**Architecture:** A dedicated startup branch creates only an Arm with a hardware session. Checked motor snapshots and local input edges drive the existing trajectory supervisor. A bounded background logger and a separate offline verifier preserve evidence.

**Tech Stack:** RobotPy 2026.2.2, robotpy-rev 2026.0.4, commands2, Elastic, WPILOG and sibling try-sysid.

**Spec:** [Approved hardware design](../specs/2026-12-25-arm-hardware-sysid-design.md)

## Global Constraints

- Local worktree only, no deployment, live robot, production gain or analyzer edits. Default mode off and no qualified profiles.
- Home 90°/180°, restrained command zero, drift <2°, 20°/s and 36°/s² actual ceilings. Independent evidence mandatory; estimates cannot certify peaks.
- No dashboard motion. Disabled selection and confirmation; enabled Teleop arm only. New Xbox press per leg.
- Original robot venv, `PYTHON_CPU_COUNT=4`. Focused tests via `python -m robotpy test -- -k EXPR`. Run the full `python -m robotpy test` before committing.

## Review Focus

1. A pending dashboard request crossing an enable boundary must expire.
2. Reset, stale data, loss of controller or output disagreement cannot leave stale voltage.
3. Holding overlapping Xbox buttons cannot restart a leg after release or reconnect.
4. Disable after successful home must preserve evidence; interrupted moves cannot earn credit.
5. No startup path can initialize normal controls on a dedicated-mode failure.

---

### Task 1: Commissioning and local operator state

**Files:** `constants.py`, `subsystems/arm_hardware.py`, `subsystems/arm_experiment.py`, `tests/test_arm_hardware.py`.
**Interfaces:** `HardwareProfile` holds reviewed limits and evidence; `Observation` contains six motor readings. `HardwareSession.tick(observation, controls)` returns a shoulder/elbow voltage pair. Reuse `Experiment` with injectable effort and abort.

- [ ] Test `test_inspection`, `test_handoff`, `test_reject`, `test_walk` for `assert volts == (0., 0.)` when blocked; use both signs, fixtures, 1 s stationary windows at ≤0.05°/s and `assert not session.armed` after disable. Require fresh release and reject overlap.
- [ ] Run focused `arm_hardware`, expect missing module, implement immutable profiles, health checks, reference offsets, consent invalidation, independent reserve, first-fault handling and input transitions. Require both returns per speed at 5/10/15°/s.
- [ ] Run focused tests and existing `arm_experiment` tests expecting no failures.

### Task 2: Record and evaluate hardware evidence

**Files:** `subsystems/arm_hardware_log.py`, `subsystems/arm_recording.py`, `tools/arm_hardware_report.py`, `tools/arm_audit.py`, `tools/arm_report.py`, `tools/test_arm_hardware_report.py`, `tests/test_arm_hardware.py`.
**Interfaces:** `HardwareLog` consumes immutable frames plus measured snapshots; `evaluate(folder: Path)` verifies one closed hardware session.

- [ ] Test `test_hardware_log` and `test_hardware_report` for measured voltage, dropped/partial rows, mixed IDs, missing returns and `assert result["train"] == []` on incomplete coverage. Run before adding the writer and verifier.
- [ ] Queue snapshots without blocking; use a new UUID directory, write measured applied volts, sample bounds and device health, finalize digest and status on disable. Audit source, monotonic timestamps, eligibility and return links. Share selection and replay without simulator truth; only 5/15 train and 10 replay.
- [ ] Verify focused robot tests and `D:\Program\Hardware\try-sysid\.venv\Scripts\python.exe -m pytest -q tools` pass.

### Task 3: Device adapter, startup, SmartDashboard and operator instructions

**Files:** `robot.py`, `physics.py`, `subsystems/arm.py`, `subsystems/arm_hardware_io.py`, `elastic-layout.json`, `tests/test_arm_hardware_io.py`, `docs/arm/hardware-sysid.md`.
**Interfaces:** `Arm.periodic()` calls the adapter's `periodic()`; `publish()` runs at 10 Hz. Four command widgets under `/SmartDashboard/Arm SysId/`.

- [ ] Test `test_dedicated` with `assert not hasattr(robot, "swerve")` and `assert not hasattr(robot,"debug")`; test command modes, layout topic parity and configuration failure. Run focused `arm_hardware_io` before wiring.
- [ ] Configure CAN 4–9 brake, check errors, readback, periodic frame timeout and measured bus, duty, current and encoders. Require reviewed timing bounds. Keep inactive outputs zero. Add startup isolation and simulation guard. Wire disabled setup and Teleop arming separately from RB/LB/POV up/B.
- [ ] Add Elastic tab and printable guide including prerequisites, blockers, fault handling, retrieval, analysis and restoration. Run focused tests, both full suites, `git diff --check`, commit scoped files locally and request a whole-change review.
