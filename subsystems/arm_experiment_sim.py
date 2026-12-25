"""Bridge the 20 ms arm controller and pyfrc's following physics interval."""

from dataclasses import replace
import math
import os
from pathlib import Path

import wpilib

from constants import ArmExperimentConstants as C, Pair, Peaks
from physics import screen
from subsystems.arm_experiment import Experiment, Frame, Sample, ZERO
from subsystems.arm_profile import Qualification
from subsystems.arm_recording import Recording

REST = Peaks(ZERO, ZERO, False)


class SimSession:
    def __init__(self, qualification: Qualification, path: Path) -> None:
        if (not wpilib.RobotBase.isSimulation() or os.getenv("ARM_EXPERIMENT_SIM") != "1"
                or wpilib.DriverStation.isEnabled()):
            raise RuntimeError("Select a fixture only in the disabled capture simulator")
        if (qualification.active not in ("elbow", "shoulder")
                or qualification.accel not in C.kAccelCapsRadPerSecSquared
                or not math.isfinite(qualification.kp) or path.exists()
                or qualification != screen(qualification.active, qualification.kp)):
            raise ValueError("Expected signed qualification trials and a new log path")
        self.controller = Experiment(qualification)
        self.log = Recording(path, qualification.active)
        self.last: Frame | None = None
        self.pending: Frame | None = None
        self.applied: Pair | None = None
        self.sensor_t = -1.
        self.locked = False
        self.authority = True
        self.peaks = REST
        self.peak_fault = False
        self.idle_disable = False
        self.awaiting_arm = False

    def observe(self, now: float, locked: bool, peaks: Peaks) -> None:
        """Latch even a single violating substep until the controller sees it."""
        self.sensor_t, self.locked = now, locked
        old = self.peaks
        self.peaks = Peaks(
            (max(old.speed[0], peaks.speed[0]), max(old.speed[1], peaks.speed[1])),
            (max(old.accel[0], peaks.accel[0]), max(old.accel[1], peaks.accel[1])),
            old.outside or peaks.outside,
        )
        self.peak_fault |= (peaks.outside or max(peaks.speed) > C.kMaxSpeedRadPerSec
                            or max(peaks.accel) > C.kMaxAccelRadPerSecSquared)

    def applied_input(self, volts: Pair, powered: bool) -> None:
        """Consume a request once, allowing identical split physics updates."""
        self.authority &= powered
        frame = self.pending
        if frame is None:
            if self.applied is not None and self.applied != volts:
                self.authority = False
            return
        self.pending = None
        self.applied = volts
        self.authority &= all(math.isclose(a, b, abs_tol=1e-7, rel_tol=1e-6)
                              for a, b in zip(volts, frame.volts))
        self.log.append(frame, volts)

    def disable(self) -> None:
        self.pending = None
        self.applied = None

    def tick(self, t: float, q: Pair, v: Pair, enabled: bool) -> Pair:
        if not enabled:
            self.disable()
        elif self.pending is not None:
            # A control tick passed without the plant consuming its input.
            self.authority = False
        sample = Sample(t, self.sensor_t, q, v, self.peaks, enabled,
                        self.log.healthy, self.authority, self.locked)
        self.peaks = REST
        self.peak_fault = False
        previous = self.last
        if not enabled and self.controller.phase == "ready":
            # A completed return must keep its final disposition across disable.
            self.idle_disable = True
        if (enabled and self.awaiting_arm and previous
                and self.controller.phase == "suppressed"):
            # Keep the disabled sample as the supervisor's last tick. A new
            # explicit arm must consume a strictly newer encoder observation.
            frame = replace(previous, sample=sample)
        else:
            frame = self.controller.tick(sample)
            self.awaiting_arm = not enabled
        if self.idle_disable and frame.phase == "suppressed":
            frame = replace(frame, leg_id=0, outbound_id=None)
        else:
            self.idle_disable = False
        self.last = frame
        if enabled:
            self.pending = frame
            self.applied = None
        else:
            if previous and previous.sample.enabled:
                self.log.append(frame, ZERO)
            self.authority = True
        return frame.volts
