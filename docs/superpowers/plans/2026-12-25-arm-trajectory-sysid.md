# Home-locked arm trajectory SysId implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Measure the simulated arm one joint at a time, prove which motions respect the limits, and assess what the existing analyzer can identify.

**Architecture:** A pure motion controller proposes bounded references; a separate monitor checks measurements and simulated peaks. `Arm.periodic()` owns outputs and a simulation-only command requests moves. A local capture harness exercises the robot; a separate offline process selects completed sweeps and evaluates the fit.

**Tech Stack:** Python 3.14, RobotPy 2026.2.2, commands2, pyfrc, REV simulation, WPILOG, sibling `try-sysid` `e1ced4e`.

**Spec:** [Approved design](../specs/2026-12-25-arm-trajectory-sysid-design.md) — read alongside this plan.

## Global Constraints

- Simulation only, no grabber load. Do not deploy, enable hardware characterization, edit `try-sysid`, replace production gains or alter ordinary arm/steering behavior.
- Actual motion including stops: **20°/s** and **36°/s²** maximum. Continuous radians, seconds and volts internally. Reject passive drift ≥2°. Check all physics substeps.
- Home (90°, 180°). Elbow first: shoulder fixed at 90°, envelope 135°–225°, targets 150°/210°. Shoulder second: elbow fixed at 180°, envelope 60°–120°, targets 70°/110°. Also enforce `ArmConstants` travel 25°–145° and −180°–540°.
- Explicit arming and hold-to-run. Separate return. 5, 10, 15°/s in order per joint. No speed escalation after a failed stage. No voltage steps or automatic homing.
- One file per fixture. Train on accepted 5 and 15°/s sweeps only. Reserve 10°/s for independent replay. Report blocked motion and rejected fits honestly.
- The simulator freezes on disable. Unpowered motion, physical restraints, clearance and hardware safety remain unverified.

## Review Focus

1. A substep spike hidden by safe 20 ms averages invalidates the run (Task 1).
2. Negative-direction braking reserves space at the lower boundary, even with a delayed sample (Task 2).
3. A release or fault between outbound completion and return never earns progression credit (Task 3).
4. A log timestamp rollback or truncated sweep cannot leak into the fit (Tasks 4 and 6).
5. Held inputs or dashboard changes during a disable/enable cycle cannot restart motion or change gains (Task 5).

---

## Working conventions and file map

Use the isolated `arm-trajectory-design` checkout. The original checkout supplies the environment only. In PowerShell:

```powershell
. D:\Program\Hardware\try-robotpy\.venv\Scripts\Activate.ps1
$analysis = 'D:\Program\Hardware\try-sysid\.venv\Scripts\python.exe'
python -m robotpy test
```

Baseline: 78 passed, one `TestController` collection warning. Use `-k` for focused robot tests; never pass a test file to RobotPy. Run the bare suite before **each** commit and require zero failures. Each commit below stages only the files named for that task. No NT connection required. Keep generated files under ignored `logs/`, in a fresh directory for every experiment.

| Responsibility | Files |
|---|---|
| Physical constraints and peak measurements | `physics.py`, `constants.py` |
| Smooth reference and voltage calculation | `subsystems/arm_profile.py` |
| Run ownership, monitoring and progression | `subsystems/arm_experiment.py` |
| Recording and post-capture audit | `subsystems/arm_recording.py`, `tools/arm_report.py` |
| Robot adapter and command lifecycle | `subsystems/arm.py`, `commands/arm_experiment.py`, `robot.py` |
| Repeatable experiments and evidence | `tests/test_arm_capture.py`, `docs/arm/trajectory-results.md` |

Use Python type annotations throughout. `Joint = Literal["elbow", "shoulder"]` always names the **moving** joint; `Pair = tuple[float, float]` always orders shoulder then relative elbow. Define both in `constants.py` with the experiment constants. Tests below show the required assertions; define the named local fixtures in the indicated test files.

### Task 1: Measure the locked plant at the real output cadence

**Files:** Modify `constants.py` after `ArmConstants`, `physics.py:76–240`. Create `tests/test_arm_fixture.py`.

**Interfaces:** Consume `_ArmSim.update(first_voltage: float, second_voltage: float, dt: float) -> None`. Add `_ArmSim.select_fixture(active: Joint | None) -> None`, `_ArmSim.take_peaks() -> Peaks` and `_ArmSim.truth(active: Joint) -> tuple[float, float, float]` returning `(kV, kA, kG_effective)`. `Peaks` in `constants.py` holds absolute `speed: Pair`, `accel: Pair`, `outside: bool` since the previous read. No imports from `physics.py` in robot code.

- [ ] **1. Write the fixture tests.** Initialize at home, excite for 20 ms, also run the same input with no fixture. In `test_hidden_elbow_peak`, use **0.003 V in an isolated physics test only**:

```python
assert sim.theta1 == math.pi / 2 and sim.omega1 == 0
assert abs(sim.omega2) / 0.020 < math.radians(36)
assert sim.take_peaks().accel[1] > math.radians(36)
assert sim.take_peaks().accel == (0.0, 0.0)
```

  In `test_folded_fixture` assert `sim.theta2 == math.pi and sim.omega2 == 0` and `sim.omega1 != 0`; in `test_unlocked` assert both speeds change. For each locked axis check the first substep against `generalized_force / Mii`. Assert `kA/kV == pytest.approx(expected_s, rel=0.01)` for elbow `0.002268` and shoulder `0.017947`. Test two updates before draining peaks; the larger survives.
- [ ] **2. Run** `python -m robotpy test -k arm_fixture`. Expect missing fixture API.
- [ ] **3. Implement the constraint.** Add `ArmExperimentConstants` with the global limits, target pairs and speeds converted once. Select a lock only at its stationary home coordinate; never snap an off-home mechanism into place. In `_step`, leave the coupled solve untouched for `None`; otherwise solve the active row with zero passive rate and acceleration. Accumulate extrema before hard-stop clamping, including excursion flags, across every substep. Clearing the fixture restores free dynamics. Derive truth from damping plus back-EMF, diagonal inertia and gravity amplitudes divided by active torque/volt. Evaluate folded `M11` at π. Use truth only for evaluation.
- [ ] **4. Verify** `python -m robotpy test -k "arm_fixture or arm_model"` passes, including the deliberate spike detection.
- [ ] **5. Commit** after the full suite: `git add constants.py physics.py tests/test_arm_fixture.py` then `git commit -m "sim: constrain one arm joint and measure substep peaks"`.

### Task 2: Shape the trajectory and check feasibility before full sweeps

**Files:** Create `subsystems/arm_profile.py`, `tests/test_arm_profile.py`. Modify `constants.py` experiment settings and add a simulator-only function after `_ArmSim` in `physics.py`.

**Interfaces:** Consume Task 1 types and locked simulator in tests. Produce `Ref(q: float, v: float, a: float)`, `Leg(start: float, end: float, speed: float, accel: float)` with `duration: float` and `at(t: float) -> Ref`, `Brake(q: float, v: float, accel: float)` with the same sampling interface, `reserve(v: float, delay: float, accel: float) -> float` and `effort(active: Joint, q: float, ref: Ref, kp: float) -> Pair` returning `(feedback_V, feedforward_V)`.

`physics.screen(active: Joint, kp: float = 1.0) -> Qualification` returns a frozen `Qualification(active: Joint, kp: float, accel: float | None, trials: tuple[dict, ...])` defined in `subsystems/arm_profile.py`. `None` means no cap qualified. Only the simulator harness calls `screen`.

- [ ] **1. Write `test_signed_leg`, `test_short_leg`, `test_delayed_lower_stop` and `test_cadence`.** Sample both signs every millisecond. Use `r = math.radians`, `leg = Leg(r(90), r(70), r(15), r(20))` for the negative example:

```python
assert leg.at(0) == Ref(r(90), 0, 0)
assert leg.at(leg.duration) == Ref(r(70), 0, 0)
assert max(abs(p.v) for p in samples) <= r(15) + 1e-10
assert max(abs(p.a) for p in samples) <= r(20) + 1e-10
assert reserve(-r(15), .04, r(20)) > reserve(-r(15), 0, r(20)) > r(5.625)
assert r(65) - reserve(-r(15), .04, r(20)) < r(60)
```

  For 1° travel assert the peak falls below 15°/s. In the cadence test run a 5°/s start for up to 1 s per joint, holding each computed voltage for 20 ms through 40 physics substeps. Assert `first_violation is None or last_tick == first_violation`; check a known failing 20°/s² elbow trial is classified unsafe, never averaged away.
- [ ] **2. Run** `python -m robotpy test -k arm_profile`. Expect the new module to be missing.
- [ ] **3. Implement `Leg` and `Brake`.** For distance `D`, `V=min(requested, sqrt(2*A*D/π))`, `T=πV/(2A)`, cruise `D/V−T`. Integrate the spec's cosine rise using `V/2*(t−T*sin(πt/T)/π)`; mirror for braking and apply direction once. Clamp times at endpoints. A brake starts at measured velocity and travels `abs(v)*T/2`. Reserve that distance at worst-case speed `abs(v)+36°/s²*delay`, plus delay travel at that speed and 1° uncertainty. Reject nonfinite values and nonpositive rates; zero distance yields a stationary reference.
- [ ] **4. Implement the isolated simulation controller.** Use `kp=1.0 V/rad` on position error. Freeze rounded nominal simulation feedforward `1.025*v + kA*a + kG*cos(angle)` with `(kA,kG)=(0.0184,0.369)` folded shoulder and `(0.00232,0.0855)` elbow; use θ₁ or `π/2+θ₂` respectively. No static jump. Record these assumptions to expose feedback bias; never read plant truth online. Use a 20°/s² reference ceiling. Screen candidate acceleration caps `20, 10, 5, 2.5°/s²` in independent reset simulations, stopping each at its first breach. For each fixture retain the fastest cap passing both directions and a release-to-rest check with peak acceleration ≤32°/s² and sufficient stopping room. Freeze it for capture. If none passes, block that fixture. Never increase output frequency to hide a failure.
- [ ] **5. Verify** `python -m robotpy test -k arm_profile` passes; record cap, direction, peak values and first failing time/reason per trial. A capped reference unable to reach a later target is insufficient coverage.
- [ ] **6. Commit** after the full suite: `git add constants.py physics.py subsystems/arm_profile.py tests/test_arm_profile.py` then `git commit -m "feat: shape simulated arm sweeps and reserve braking travel"`.

### Task 3: Enforce safety and progression independently of command ownership

**Files:** Create `subsystems/arm_experiment.py`, `tests/test_arm_experiment.py`. Modify `constants.py` experiment settings only.

**Interfaces:** Consume `Leg`, `Brake`, `reserve`, `effort`, `Peaks`, `Qualification`. Produce `Sample(t: float, sensor_t: float, q: Pair, v: Pair, peaks: Peaks, enabled: bool, logging: bool, authority: bool, locked: bool)`, `Experiment(qualification: Qualification)`, `arm(sample: Sample) -> bool`, `press(move: Literal["forward","reverse","home"]) -> bool`, `release() -> None`, `tick(sample: Sample) -> Frame`. `Frame` contains `sample: Sample`, `ref: Ref`, `volts: Pair`, `terms: Pair`, `phase: str`, `label: str`, `target_speed: float`, `reason: str`, `valid: bool`, `leg_id: int`, `outbound_id: int | None` (links a return to its sweep). Expose `speed: float` and latched `fault: str | None`.

- [ ] **1. Write `test_progression`, `test_interrupted_return`, `test_fault_matrix`, `test_release_each_phase`.** Drive synthetic 20 ms samples through the real state machine:

```python
assert exp.arm(home) and exp.press("forward")
assert not exp.press("forward")
# After outbound settle and release:
assert exp.speed == math.radians(5) and not exp.press("reverse")
assert exp.press("home")
# Inject a fault on return:
assert exp.tick(bad).label == "none"
assert exp.fault and exp.speed == math.radians(5)
assert not exp.press("home")
```

  Pin `assert frame.volts == (0.0, 0.0)` for disable, NaN, stale feedback and authority loss. Test ≥2° drift, unlocked fixture, 20.01°/s, 36.01°/s², hidden peaks, lower/upper reserve, stall, saturation, timeout, wrong direction, tracking error and log loss. At 5°/s require contiguous ≥100 ms in [4.5, 5.5] and peak ≤5.5; reject separate 60 ms segments and 5.51 peaks. Repeat the ratios at 10 and 15. Require both returns before advancement.
- [ ] **2. Run** `python -m robotpy test -k arm_experiment`. Expect missing `Experiment`.
- [ ] **3. Implement transitions.** Start disarmed. Require enabled, fresh, locked, logging, home within 0.5° and speeds ≤0.25°/s. Distinguish outbound, endpoint hold, intentional return, braking, stopped hold and latched fault. Settle within 0.5° and 0.25°/s for 0.25 s, then log 0.5 s stationary. Only complete outbound motion has a directional label; on interruption close the interval immediately and invalidate its ID. No repeats until release. Permit a deliberate return after a clean interruption, with no progression credit. Maintain zero passive output throughout. Count a direction only after a successful return; evaluate dwell by elapsed time and peak by substeps. Mark unattainable speeds untested and block later speeds.
- [ ] **4. Implement guards before each output.** Reject stale (>40 ms), nonfinite or nonmonotonic data; compare both `Δv/Δt` and substep peaks. Use the signed boundary and 40 ms delay in `reserve`. Initial simulation trip points: >1 V requested or actuator clipping, >2° tracking error, opposing speed >0.5°/s, speed <0.25°/s for 0.5 s while commanded >2°/s, leg timeout `duration+2 s`. Abort and latch the first reason. With usable measurements, power and brake margin, keep ticking the brake then hold even after command end; otherwise suppress output and record loss of authority. Require disabled reset and fresh arming after faults. Never clip recorded peaks.
- [ ] **5. Verify** `python -m robotpy test -k arm_experiment` passes, including release during rise, cruise and fall. Check both passive groups stay at zero.
- [ ] **6. Commit** after the full suite: `git add constants.py subsystems/arm_experiment.py tests/test_arm_experiment.py` then `git commit -m "feat: guard arm experiments and qualify completed sweeps"`.

### Task 4: Write synchronized, auditable recordings

**Files:** Create `subsystems/arm_recording.py`, `tests/test_arm_recording.py`.

**Interfaces:** Consume `Frame`, `Joint`, `Pair`. Produce `Recording(path: Path, active: Joint)`, `append(frame: Frame, applied: Pair) -> bool`, `close() -> bool`, `healthy: bool`. Timestamp from `frame.sample.t` in seconds. `applied` is the actual simulator input for the interval starting at this sample.

- [ ] **1. Write `test_round_trip`, `test_clock_rollback` and `test_write_failure`** using a temporary file, `wpiutil.log.DataLogReader` and `(q₁,q₂)=(π/2,π)`, `(v₁,v₂)=(0.1,−0.3)`, applied `(0,−0.12)` distinct from requested. Decode into channel lists:

```python
assert data["position-elbow-elbow"][0] == pytest.approx(.75)
assert data["velocity-elbow-elbow"][0] == pytest.approx(-.2 / math.tau)
assert data["voltage-elbow-elbow"][0] == pytest.approx(-.12)
assert states == ["quasistatic-reverse", "none"]
assert not rec.append(older_frame, applied) and not rec.healthy
```

  Test a writer raising `OSError`, duplicate microseconds and explicit termination after interruption. Check every numeric stream shares timestamps. Check folded shoulder logs absolute link motion even with zero relative elbow speed.
- [ ] **2. Run** `python -m robotpy test -k arm_recording`. Expect missing `Recording`.
- [ ] **3. Implement** via `wpiutil.DataLogWriter` in a new file. Use positive monotonic microsecond timestamps, state transitions before samples, suffix `-{active}`, metadata `volt`, `turn`, `turns_per_second` per spec. Use `quasistatic-forward/reverse` only during outbound motion and `none` otherwise. Save `ArmExperiment/` diagnostic channels for all Frame fields, raw relative measurements, drift, freshness, `profile=closed_loop_s_curve`, and applied vs requested output. Record each leg's final disposition and return link by ID. Flush regularly outside append batches, end at `none`, flush and stop on close. Failed writes latch unhealthy; exclude unclosed or incomplete legs during audit.
- [ ] **4. Verify** `python -m robotpy test -k arm_recording` passes, including a multi-leg file.
- [ ] **5. Commit** after the full suite: `git add subsystems/arm_recording.py tests/test_arm_recording.py` then `git commit -m "feat: record synchronized paired arm measurements"`.

### Task 5: Exercise the command through the simulated robot

**Files:** Modify `robot.py:24–80,147–202`, `subsystems/arm.py:69,281–302,327–396,421–496`, `physics.py:242–318`. Create `commands/arm_experiment.py`, `tests/test_arm_experiment_sim.py`.

**Interfaces:** Consume Tasks 1–4. Produce `Robot.selectArmExperiment(qualification: Qualification, path: Path) -> bool` and `Robot.exitArmExperiment() -> bool` (disabled only), `Arm.armExperiment() -> bool`, `Arm.requestMove(move: Literal["forward","reverse","home"]) -> bool`, `Arm.releaseMove() -> None`, `Arm.lastFrame() -> Frame | None`, `MoveArmExperiment(arm: Arm, move: Literal["forward","reverse","home"], held: Callable[[], bool])` requiring `Arm`. The capture harness supplies a distinct simulated button per motion.

- [ ] **1. Write `test_sim_only`, `test_interlocks`, `test_no_restart` and `test_physics_alignment`** using `control.run_robot()` and `control.step_timing` as in `tests/test_arm_tuning.py`. Inject the simulation predicate for the hardware refusal case. Exercise enabling, button release and disable while the button stays down:

```python
assert not robot.selectArmExperiment(qualification, path)  # while enabled
assert all(m.get() == 0 for m in robot.arm.getFirstStageMotors())  # elbow sweep
assert robot.swerve.getDesiredChassisSpeeds().vx == 0
assert robot.arm.lastFrame().label == "none"  # re-enabled, no fresh arming
assert robot.arm.getGoal() == pytest.approx(robot.arm.getAngles())  # after exit
```

  Also check `vy`, `omega`, gain edits and both dashboard goal edits; ordinary tuning must work again after exit. Verify no experiment on regular startup and no hardware file creation. Compare each logged voltage and pre-step state to the corresponding simulator interval.
- [ ] **2. Run** `python -m robotpy test -k arm_experiment_sim`. Expect missing robot entry points.
- [ ] **3. Wire opt-in simulation.** Only install the capture controls when `RobotBase.isSimulation()` and `ARM_EXPERIMENT_SIM=1` at startup. In this dedicated process skip normal bindings, drive defaults, tuning commands, auto scheduling and debug execution; keep swerve stopped. Leave the ordinary startup path unchanged. Reject selection when enabled, already selected or cap unqualified. Confirm sign conventions from Task 2 before arming. Keep session entry and exit local to the harness; no remotely writable enable switch.
- [ ] **4. Wire `Arm.periodic()` and command interruption.** The command latches one fresh press and requests release on interruption or falling edge. `periodic` samples, ticks and writes both outputs exactly once, including brake/hold without a scheduled command. Suppress normal goal and tuning changes through disabled recovery. Exit only while disabled; reseed profiles, goals and dashboard caches from measured pose and frozen gains. Require a fresh release and arm after disable. Reject direct activation outside the dedicated simulation.
- [ ] **5. Connect `PhysicsEngine.update_sim` to the session.** Select the fixture by active joint; publish timestamped encoder updates and peaks to the next controller tick. Pair each pending Frame exactly once with the first actual limited motor-voltage pair used to advance from that frame's state. Detect missing or conflicting intervals. Deliver peak violations immediately to the experiment latch and preserve the evidence through the next tick. On disable discard unconsumed requests, invalidate interrupted legs and close the interval. No physics or logging work for absent sessions.
- [ ] **6. Verify** `python -m robotpy test -k "arm_experiment_sim or arm_tuning or arm_sim_wiring"` passes. Confirm startup mode isolation using a clean environment for the full suite.
- [ ] **7. Commit** after the full suite: `git add robot.py subsystems/arm.py physics.py commands/arm_experiment.py tests/test_arm_experiment_sim.py` then `git commit -m "feat: gate arm trajectory commands to an isolated simulator session"`.

### Task 6: Capture, select, replay and report

**Files:** Create `tests/test_arm_capture.py`, `tools/arm_report.py`, `tools/test_arm_report.py`, `docs/arm/trajectory-results.md`. Artifacts: `logs/<session>/{elbow,shoulder}.{wpilog,toml,manifest.json}`, `report.json`.

**Interfaces:** Consume Task 5 controls, `Recording` schema, Task 1 truth, analyzer `inspect_log`, `resolve`, `analyze`. In `tools/arm_report.py` expose `choose(records: list[dict]) -> tuple[list[str], list[str]]` (train, replay IDs), `evaluate(folder: Path) -> dict` and `python tools/arm_report.py <folder>`. Keep analyzer imports out of RobotPy test collection; use the analyzer interpreter for this tool and its tests.

- [ ] **1. Write `test_capture_fixture`** parameterized over elbow then shoulder, skipped unless `ARM_CAPTURE_DIR` is set. Use separate robot processes and isolated fixture manifests. Assert `assert path.stat().st_size > 0` for each attempted fixture, `assert not any(row["accepted"] and row["fault"] for row in rows)` and `assert attempted == [5, 10, 15][:len(attempted)]`. A blocked preflight must produce a reason and zero powered legs.
- [ ] **2. Write `test_selection`, `test_truncated`, `test_holdout` and `test_rejected_fit`** in `tools/test_arm_report.py`. Supply complete 5, 10, 15°/s pairs with IDs by speed and direction, plus truncated, duplicate, interrupted and unreturned runs:

```python
assert choose(records) == (["5+", "5-", "15+", "15-"], ["10+", "10-"])
assert report["hardware_ready"] is False
assert rejected["status"] == "inconclusive" and rejected["recommendations"] == []
assert replay["forward"]["passed"] is False  # 21% error despite a good reverse run
```

- [ ] **3. Run** `& $analysis -m pytest -q tools/test_arm_report.py` and the capture command below on a new directory. Expect missing tool and capture harness assertions to fail before implementation.
- [ ] **4. Implement capture.** Set the flag in the capture shell only. Create a fresh output directory and refuse existing fixture files. Call `screen` before selecting each fixture; use the resulting qualification for the whole session. Simulate independent arm, forward, reverse and return presses; advance 20 ms at a time with a finite timeout. Record the cap screen, constants, true coefficients, measured extrema, stop margins, timestamps, `leg_id`, final status and paired return outcomes. Stop escalation on failure; still exercise the other fixture. Preserve invalid recordings for diagnosis.
- [ ] **5. Implement offline selection.** Audit each closed file against its manifest and `inspect_log(path)` run start, end, state and stable ID. Reject duplicate content, stale/partial streams, invalid drift, lost timestamps and missing successful returns. Write schema 1, `source="simulation"`, `model="arm"`, `unit="turn"`, `motor=active`, explicit `[signals]` per spec, `median_window=1` for noiseless data. Use `shoulder_deg=90` on the paired elbow input and `assumption="pivot"` for the single-channel shoulder. Pin permitted `runs` explicitly. For incomplete coverage write a clearly marked non-runnable template with `runs=[]`, skip fitting and explain why. Never fall back to selecting the entire log.
- [ ] **6. Implement evaluation.** Call `analyze(resolve(config_path))` only for complete training sets. Preserve diagnostics including `missing_tests`; reject unresolved or unusable fits even with good replay. For eligible fits, resolve the 10°/s IDs in a separate request, call `try_sysid.processing.prepare(selection, request.processing)`, and use `try_sysid.validation.replay(model_for("arm"), segment, result.fit.gains)` from the analyzer environment, importing `model_for` from `try_sysid.models.registry`. Exclude each first sample. Require both directions with nonzero RMS and RMSE/RMS ≤20% each; compare kV within 5%, local kA and effective gravity within 10%, kS within 0.05 V of simulated truth. Report folded gravity as a difference. No same-pose validation flag, re-fitting on replay data or recommendations for inconclusive results.
- [ ] **7. Run the experiment and checks** from the worktree with a fresh path:

```powershell
$folder = Join-Path $PWD "logs\arm-$([guid]::NewGuid())"
$env:ARM_CAPTURE_DIR = $folder
$env:ARM_EXPERIMENT_SIM = '1'
try { python -m robotpy test -k test_capture_fixture } finally {
    Remove-Item Env:ARM_CAPTURE_DIR, Env:ARM_EXPERIMENT_SIM
}
& $analysis -m pytest -q tools/test_arm_report.py
& $analysis tools/arm_report.py $folder
```

  Expect passing harness checks, explicit per-joint outcomes and `hardware_ready=false`. A documented physical or identification failure is allowed. Missing evidence or a tool error fails verification. Compare direction residuals, a one-tick synthetic delay and a separate bounded feedback sensitivity trial (`kp=0.8`, repeat preflight, separate logs). Never mix sensitivity runs with nominal training; mark unavailable comparisons with reasons.
- [ ] **8. Write the results note** with commands, artifact paths, measured bounds and threshold rationale, abort/disable evidence, motion coverage, fit errors, replay and limitations. Include CAD, fixture strength, independent protection, homing, electrical limits, sampling, debug isolation and separate approval as hardware prerequisites. Do not claim clearance or safety from a simulated pass.
- [ ] **9. Commit** after the full suite: `git add tests/test_arm_capture.py tools/arm_report.py tools/test_arm_report.py docs/arm/trajectory-results.md` then `git commit -m "test: capture and evaluate home-locked arm trajectories"`.
