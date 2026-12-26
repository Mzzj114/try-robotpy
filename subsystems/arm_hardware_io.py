"""Dedicated arm inspection/characterization adapter. See docs/arm/hardware-sysid.md.

REV status timeout: https://robotpy.readthedocs.io/projects/rev/en/stable/rev/SparkLowLevel.html
"""
from collections.abc import Callable
import math
import os
from pathlib import Path
from typing import TypeVar

import commands2
import rev
import wpilib

from constants import ArmConstants as A, ArmExperimentConstants as C, OIConstants, Pair
from subsystems.arm_experiment import HOME, ZERO
from subsystems.arm_hardware import Controls, HardwareSession, Motor, Observation, PROFILES
from subsystems.arm_hardware_log import HardwareLog

DS = wpilib.DriverStation
CLOCK = wpilib.Timer.getFPGATimestamp
PREFIX = "Arm SysId/"
ACTIONS = {"Select Elbow": "elbow", "Select Shoulder": "shoulder",
           "Confirm Home and Restraint": "confirm", "Start Arm Characterization": "arm"}
PERIOD_MS = 5
# REV enforces at least 2.1 periods. Round up and also budget the full batch read.
TIMEOUT_MS = 11
T = TypeVar("T")


def mode() -> str:
    if DS.isEStopped() or not DS.isDSAttached():
        return "blocked"
    if DS.isDisabled():
        return "disabled"
    return "teleop" if DS.isTeleopEnabled() else "blocked"


class Requests:
    """Single-use, same-mode dashboard commands consumed on the main thread."""
    def __init__(self) -> None:
        self.pending: tuple[str, str, float] | None = None
        self.after = 0.

    def boundary(self, t: float) -> None:
        self.pending = None
        self.after = t

    def submit(self, name: str, state: str, t: float) -> None:
        self.pending = (name if self.pending is None else "", state, t)

    def take(self, state: str, now: float) -> str:
        pending, self.pending = self.pending, None
        if not pending:
            return ""
        name, submitted, t = pending
        expected = "teleop" if name == "arm" else "disabled"
        return name if submitted == state == expected and self.after < t <= now and now-t <= .04 else ""


def checked(m: rev.SparkMax, getter: Callable[[], T]) -> T:
    value = getter()
    if m.getLastError() != rev.REVLibError.kOk:
        raise RuntimeError(f"CAN {m.getDeviceId()} {getter.__name__} failed")
    return value


def configure(m: rev.SparkMax, current: int | None) -> str:
    """Configure once while disabled; refuse stale readback or a failed write."""
    cfg = rev.SparkMaxConfig()
    cfg.apply(rev.SparkBaseConfig.Presets.REV_Vortex())
    cfg.setIdleMode(rev.SparkBaseConfig.IdleMode.kBrake)
    cfg.inverted(False)
    cfg.disableFollowerMode()
    if current is not None:
        cfg.smartCurrentLimit(current)
    shoulder = m.getDeviceId() in A.kFirstStageMotorIDs
    position = A.kFirstStageEncoderPositionFactor if shoulder else A.kSecondStageEncoderPositionFactor
    velocity = A.kFirstStageEncoderVelocityFactor if shoulder else A.kSecondStageEncoderVelocityFactor
    cfg.encoder.positionConversionFactor(position)
    cfg.encoder.velocityConversionFactor(velocity)
    # REV status 0 is mandatory; its deprecated AlwaysOn setters are no-ops.
    status0 = ("appliedOutput", "busVoltage", "outputCurrent")
    signals = (*status0, "primaryEncoderPosition", "primaryEncoderVelocity", "faults", "warnings")
    for signal in signals:
        if signal not in status0:
            getattr(cfg.signals, signal + "AlwaysOn")(True)
        getattr(cfg.signals, signal + "PeriodMs")(PERIOD_MS)
    if m.configure(cfg, rev.ResetMode.kResetSafeParameters,
                   rev.PersistMode.kNoPersistParameters) != rev.REVLibError.kOk:
        raise RuntimeError(f"CAN {m.getDeviceId()} configuration failed")
    m.setPeriodicFrameTimeout(TIMEOUT_MS)
    a = m.configAccessor
    if (checked(m, a.getIdleMode) != rev.SparkBaseConfig.IdleMode.kBrake
            or checked(m, a.getInverted) or checked(m, m.isFollower)
            or current is not None and checked(m, a.getSmartCurrentLimit) != current
            or not math.isclose(checked(m, a.encoder.getPositionConversionFactor), position, rel_tol=1e-6)
            or not math.isclose(checked(m, a.encoder.getVelocityConversionFactor), velocity, rel_tol=1e-6)):
        raise RuntimeError(f"CAN {m.getDeviceId()} configuration mismatch")
    for signal in signals:
        prop = "get" + signal[0].upper() + signal[1:]
        if (checked(m, getattr(a.signals, prop + "PeriodMs")) != PERIOD_MS
                or signal not in status0 and not checked(m, getattr(a.signals, prop + "AlwaysOn"))):
            raise RuntimeError(f"CAN {m.getDeviceId()} {signal} timing mismatch")
    # Establish a new reset epoch only at disabled startup, never after confirmation.
    if not DS.isDisabled() or m.clearFaults() != rev.REVLibError.kOk:
        raise RuntimeError("need disabled startup and clean device status")
    return checked(m, m.getFirmwareString)


def read_motor(m: rev.SparkMax) -> Motor:
    encoder = m.getEncoder()
    warnings = checked(m, m.getWarnings)
    sticky = checked(m, m.getStickyWarnings)
    return Motor(checked(m, encoder.getPosition), checked(m, encoder.getVelocity),
                 checked(m, m.getAppliedOutput), checked(m, m.getBusVoltage),
                 checked(m, m.getOutputCurrent), checked(m, m.getFaults).rawBits,
                 checked(m, m.getStickyFaults).rawBits, warnings.rawBits, sticky.rawBits,
                 warnings.hasReset or sticky.hasReset)


class HardwareIO:
    def __init__(self) -> None:
        self.pad = wpilib.XboxController(OIConstants.kDriverControllerPort)
        self.requests = Requests()
        self.motors: list[rev.SparkMax] = []
        self.log: HardwareLog | None = None
        self.last: Observation | None = None
        self.maxima = ZERO
        self.problem = ""
        self.stop_error = ""
        self.sim = wpilib.RobotBase.isSimulation()
        profiles = {} if self.sim else PROFILES
        self.session = HardwareSession(profiles)
        self.blockers = {j: ", ".join(p.blockers()) for j, p in profiles.items()}
        if os.getenv("ARM_EXPERIMENT_SIM") == "1" or DS.isEnabled():
            self.session.inhibit("Conflicting mode or enabled startup")
        valid = [p for key, p in profiles.items() if p.joint == key and not p.blockers()]
        current = min((p.current_a for p in valid), default=None)
        if len({p.current_a for p in valid}) > 1:
            self.session.inhibit("Conflicting current limits")
        if DS.isDisabled():
            for can_id in A.kFirstStageMotorIDs + A.kSecondStageMotorIDs:
                try:
                    motor = rev.SparkMax(can_id, rev.SparkLowLevel.MotorType.kBrushless)
                    self.motors.append(motor)
                    firmware = configure(motor, current)
                    if any(p.firmware != firmware for p in valid):
                        raise RuntimeError(f"CAN {can_id} firmware mismatch")
                except Exception as exc:
                    self.session.inhibit(str(exc) or "startup failed")
        self.commands = []
        for title, name in ACTIONS.items():
            command = commands2.InstantCommand(lambda key=title: self._request(key))
            if name != "arm":
                command = command.ignoringDisable(True)
            command.setName(title)
            self.commands.append(command)
            wpilib.SmartDashboard.putData(PREFIX + title, command)
        self.publish()

    def _request(self, title: str) -> None:
        # A queued command may initialize after a mode change. Use the incoming
        # NetworkTables write time on the roboRIO's local clock, not callback time.
        entry = wpilib.SmartDashboard.getEntry(PREFIX + title + "/running")
        if entry.getBoolean(False):
            self.requests.submit(ACTIONS[title], mode(), entry.getLastChange() / 1e6)

    def _buttons(self) -> tuple[str, ...]:
        buttons = []
        for name, down in (("abort", self.pad.getBButton()), ("forward", self.pad.getRightBumperButton()),
                           ("reverse", self.pad.getLeftBumperButton()), ("home", self.pad.getPOV() == 0)):
            if down:
                buttons.append(name)
        return tuple(buttons)

    def _tick(self) -> Pair:
        start = CLOCK()
        state = mode()
        action = self.requests.take(state, start)
        connected = (self.pad.isConnected() and self.pad.getButtonCount() >= 6
                     and self.pad.getPOVCount() >= 1)
        buttons = self._buttons() if connected else ()
        s = self.session
        readings = tuple(read_motor(m) for m in self.motors)
        now = CLOCK()
        extra = max((p.extra_age_s for p in s.profiles.values() if not p.blockers()), default=0.)
        # Require an independently qualified upper bound including firmware filtering.
        age = TIMEOUT_MS/1000 + extra + now-start
        obs = Observation(now, now-age, readings)
        if self.last and s.confirmed and obs.sensor_t <= self.last.t:
            raise RuntimeError("overlapping status freshness windows")
        self.last = obs
        recording = bool(self.log and self.log.healthy)
        if state != mode() or wpilib.RobotController.isBrownedOut():
            raise RuntimeError("mode change during read or brownout")
        was_confirmed = s.confirmed
        output = s.tick(obs, Controls(state, action, buttons, connected, True, recording))
        if self.log and self.log.error:
            self.problem = self.log.error
        if not was_confirmed and s.confirmed and s.profile:
            if self.log and not self.log.done.is_set():
                raise RuntimeError("previous log still closing")
            self.maxima = ZERO
            self.log = HardwareLog(Path("/home/lvuser/logs/arm-sysid"), s.profile)
        if s.controller and s.frame and s.frame.sample.t == now:
            self.maxima = (max(*s.frame.sample.peaks.speed, self.maxima[0]),
                           max(*s.frame.sample.peaks.accel, self.maxima[1]))
            if self.log and recording and not self.log.append(s.frame, obs, s.margin):
                self.problem = self.log.error
        return output

    def periodic(self) -> None:
        """Called only by Arm.periodic. Exceptions cannot leave a previous request active."""
        try:
            output = self._tick()
            if not DS.isTeleopEnabled() or self.sim:
                output = ZERO
            for index, motor in enumerate(self.motors):
                motor.setVoltage(output[index//3])
                if motor.getLastError() != rev.REVLibError.kOk:
                    raise RuntimeError(f"CAN {motor.getDeviceId()} output failed")
            s = self.session
            if self.log and not self.log.closing and not s.confirmed:
                reason = s.fault or ("incomplete" if not s.frame or s.frame.phase != "ready" else "")
                self.log.finish(reason, self.last)
        except Exception as exc:
            self.problem = str(exc) or "I/O failure"
            self.session.inhibit(self.problem)
            lost = []
            for motor in self.motors:
                try:
                    checked(motor, motor.stopMotor)
                except Exception:
                    lost.append(str(motor.getDeviceId()))
            if lost and not self.stop_error:
                self.stop_error = "DISABLE: stop unconfirmed CAN " + ", ".join(lost)
                wpilib.reportError(self.stop_error)
            if self.log:
                self.log.finish(self.stop_error or self.session.fault, self.last)

    def publish(self) -> None:
        s, obs = self.session, self.last
        blocked = self.blockers.get(s.joint, "No qualified hardware profile")
        if self.sim:
            blocked = "Simulation: inspection only"
        info = {
            "Mode": "INHIBITED" if s.fault or not s.profile else ("ARMED" if s.armed else "Disarmed"),
            "Fixture": {"elbow": "Elbow moving / restrain shoulder 90 deg",
                        "shoulder": "Shoulder moving / fasten elbow 180 deg"}.get(s.joint, "None"),
            "Home": "Manually confirmed" if s.confirmed else "Unconfirmed / raw angles",
            "Next": s.message,
            "Blockers": self.stop_error or s.fault or self.problem or blocked or (
                "Clear" if s._verified and self.log and self.log.healthy else "Verify home and log"),
            "Fault": self.stop_error or s.fault or "None",
            "Recording": "Closed" if not self.log else
                (self.log.error or ("Saved" if self.log.done.is_set() else
                                    "Recording" if self.log.healthy else "Opening / closing")),
            "Folder": str(self.log.folder) if self.log else "-",
            "Phase": s.controller.phase if s.controller else "Disarmed",
            "Speed": f"{math.degrees(s.controller.speed):.0f} deg/s" if s.controller else "-",
            "Heartbeat": f"{CLOCK():.1f} s",
            "Peaks": f"{math.degrees(self.maxima[0]):.3f} deg/s | {math.degrees(self.maxima[1]):.3f} deg/s² est.",
            "Margin": f"{math.degrees(s.margin):.2f} deg" if s.controller else "-",
            "Age": f"{1000*(CLOCK()-obs.sensor_t):.1f} ms bound" if obs else "-",
            "Drift": f"{math.degrees(s.q[int(s.joint == 'shoulder')]-HOME[int(s.joint == 'shoulder')]):.4f} deg"
                     if s.confirmed else "-",
        }
        for i, name in enumerate(("Shoulder", "Elbow")):
            text = "-"
            if obs and len(obs.motors) == 6:
                m = obs.motors[i*3]
                amps = max(x.current for x in obs.motors[i*3:i*3+3])
                text = (f"{math.degrees(s.q[i] if s.confirmed else m.q):.3f} deg | "
                        f"{math.degrees(m.v):.3f} deg/s | {math.degrees(s.a[i]):.2f} deg/s² est. | "
                        f"{m.volts:.3f} V | {amps:.1f} A max")
            info[name] = text
        for key, value in info.items():
            wpilib.SmartDashboard.putString(PREFIX + key, value)
