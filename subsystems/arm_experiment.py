"""Arm motion supervisor. Keep ticking after command release.

See docs/superpowers/specs/2026-12-25-arm-trajectory-sysid-design.md.
"""

from dataclasses import dataclass
import math
from typing import Callable, Literal

from constants import ArmConstants, ArmExperimentConstants as C, Joint, Pair, Peaks
from subsystems.arm_profile import Brake, Leg, Qualification, Ref, effort, reserve

HOME = ArmConstants.kStowPoseRadians
ZERO = (0., 0.)
Move = Literal["forward", "reverse", "home"]


@dataclass(frozen=True)
class Sample:
    """Times in seconds, shoulder and relative elbow in radians and rad/s."""

    t: float
    sensor_t: float
    q: Pair
    v: Pair
    peaks: Peaks
    enabled: bool
    logging: bool
    authority: bool  # False on actuator clipping or power loss.
    locked: bool


@dataclass(frozen=True)
class Frame:
    sample: Sample
    ref: Ref
    volts: Pair
    terms: Pair  # Active feedback, feedforward
    phase: str
    label: str
    target_speed: float
    reason: str
    valid: bool
    leg_id: int
    outbound_id: int | None


def _unusable(s: Sample, prev: Sample | None) -> str:
    if not s.enabled:
        return "disabled"
    if not s.authority:
        return "authority"
    if not all(map(math.isfinite, (s.t, s.sensor_t, *s.q, *s.v, *s.peaks.speed, *s.peaks.accel))):
        return "nonfinite"
    if s.t - s.sensor_t > C.kMaxAgeSeconds + 1e-12:
        return "stale"
    if s.sensor_t > s.t or (prev and (s.t <= prev.t or s.sensor_t <= prev.sensor_t)):
        return "time"
    return ""


def _start_speed_ok(s: Sample) -> bool:
    return max(map(abs, s.v)) <= C.kStartRadPerSec


def _home(s: Sample) -> bool:
    return all(abs(q - h) <= C.kToleranceRadians for q, h in zip(s.q, HOME))


class Experiment:
    """One fixed active joint; command ownership never controls the stop loop."""

    def __init__(self, qualification: Qualification, *,
                 model: Callable[[Joint, float, Ref, float], Pair] = effort) -> None:
        self._model = model
        self.active = qualification.active
        self.i = 1 if self.active == "elbow" else 0
        self._kp = qualification.kp
        self._accel = qualification.accel
        self.phase = "disarmed"
        self.fault: str | None = None
        self._reset = False
        self._last: Sample | None = None
        self._leg_counter = 0
        self._leg_id = 0
        self._outbound_id: int | None = None
        self._stage = 0
        self._target_speed = self.speed
        self._passed: set[str] = set()
        self._blocked = self._held = self._valid = False
        self._reason = self._direction = ""
        self._motion: Leg | Brake | None = None
        self._start = 0.
        self._ref = Ref(HOME[self.i], 0, 0)

    @property
    def speed(self) -> float:
        return C.kSpeedsRadPerSec[self._stage]

    def arm(self, sample: Sample) -> bool:
        if self.phase != "disarmed" and not self._reset:
            return False
        if (self._accel not in C.kAccelCapsRadPerSecSquared or not math.isfinite(self._kp)
                or _unusable(sample, self._last) or not _home(sample) or not _start_speed_ok(sample)
                or self._violation(sample, None)):
            return False
        self._last = sample
        self._reset = self._held = self._valid = False
        self._reason = ""
        self.fault = None
        self._motion = None
        self._outbound_id = None
        self._leg_id = 0
        self._ref = Ref(sample.q[self.i], 0, 0)
        self.phase = "ready"
        return True

    def press(self, move: Move) -> bool:
        if self._held or self.fault or self._last is None or self._accel is None:
            return False
        s = self._last
        if not _start_speed_ok(s):
            return False
        if move == "home":
            if self.phase not in ("endpoint_hold", "stopped_hold") or not self._at_rest(s):
                return False
            target = HOME[self.i]
            self._outbound_id = self._outbound_id or self._leg_id
            self.phase = "return"
        else:
            if (self.phase != "ready" or self._blocked or move in self._passed
                    or not _home(s) or move not in ("forward", "reverse")):
                return False
            self._outbound_id = None
            self._direction = move
            target = (C.kUpperTargetsRadians if move == "forward" else C.kLowerTargetsRadians)[self.i]
            self._reason = ""
            self._valid = True
            self._peak = 0.
            self._in_band: float | None = None
            self._covered = False
            self.phase = "outbound"
        self._held = True
        self._leg_counter += 1
        self._leg_id = self._leg_counter
        self._target_speed = self.speed
        self._motion = Leg(s.q[self.i], target, self.speed, self._accel)
        self._start = s.t
        self._stable: float | None = None
        self._stall: float | None = None
        return True

    def release(self) -> None:
        self._held = False
        if isinstance(self._motion, Leg):
            # Retain the leg to check direction and tracking on the release tick.
            self._valid = False
            self._reason = "interrupted"
            self.phase = "braking"

    def _violation(self, s: Sample, prev: Sample | None) -> str:
        i, p = self.i, 1 - self.i
        if not s.locked:
            return "fixture"
        if abs(s.q[p] - HOME[p]) >= C.kPassiveDriftRadians - 1e-12:
            return "drift"
        if (s.peaks.outside
                or not ArmConstants.kFirstStageMinAngle <= s.q[0] <= ArmConstants.kFirstStageMaxAngle
                or not ArmConstants.kSecondStageMinAngle <= s.q[1] <= ArmConstants.kSecondStageMaxAngle
                or not C.kMinRadians[i] <= s.q[i] <= C.kMaxRadians[i]):
            return "position"
        if max(map(abs, (*s.v, *s.peaks.speed))) > C.kMaxSpeedRadPerSec:
            return "speed"
        if max(map(abs, s.peaks.accel)) > C.kMaxAccelRadPerSecSquared:
            return "acceleration"
        if prev:
            dt = s.sensor_t - prev.sensor_t
            if any(abs(v - old) > C.kMaxAccelRadPerSecSquared * dt + 1e-12
                   for v, old in zip(s.v, prev.v)):
                return "acceleration"
        return "" if s.logging else "logging"

    def _margin(self, s: Sample) -> bool:
        assert self._accel is not None
        i = self.i
        q, v = s.q[i], s.v[i]
        # At rest allow for motion toward either boundary during the delay.
        room = min(q - C.kMinRadians[i], C.kMaxRadians[i] - q)
        if v:
            room = C.kMaxRadians[i] - q if v > 0 else q - C.kMinRadians[i]
        return room >= reserve(v, C.kStopDelaySeconds, self._accel)

    def _tracking(self, s: Sample, elapsed: float) -> str:
        q, v = s.q[self.i], s.v[self.i]
        if abs(q - self._ref.q) > C.kTrackingRadians:
            return "tracking"
        motion = self._motion
        if motion is None:
            return ""
        direction = motion.end - motion.start if isinstance(motion, Leg) else motion.v
        if direction * v < 0 and abs(v) > C.kOpposingRadPerSec:
            return "direction"
        if elapsed > motion.duration + C.kTimeoutAllowanceSeconds:
            return "timeout"
        if abs(self._ref.v) > C.kStallCommandRadPerSec and abs(v) < C.kRestRadPerSec:
            if self._stall is None:
                self._stall = s.sensor_t
            if s.sensor_t - self._stall >= C.kStallSeconds - 1e-12:
                return "stall"
        else:
            self._stall = None
        return ""

    def _brake(self, s: Sample) -> None:
        assert self._accel is not None
        self._motion = Brake(s.q[self.i], s.v[self.i], self._accel)
        self._ref = self._motion.at(0)
        self._start = s.t
        self._stable = self._stall = None
        self.phase = "braking"

    def _at_rest(self, s: Sample) -> bool:
        return (abs(s.q[self.i] - self._ref.q) <= C.kToleranceRadians
                and abs(s.v[self.i]) <= C.kRestRadPerSec)

    def _advance(self, s: Sample, elapsed: float) -> None:
        motion = self._motion
        if motion is None:
            return
        v = s.v[self.i]
        # Peak qualification spans settling and hold; speed dwell is motion-only.
        if isinstance(motion, Leg) and self._outbound_id is None:
            self._peak = max(self._peak, abs(v), abs(s.peaks.speed[self.i]))
        if self.phase == "outbound":
            signed = v if self._direction == "forward" else -v
            if .9 * self.speed <= signed <= 1.1 * self.speed:
                if self._in_band is None:
                    self._in_band = s.sensor_t
                self._covered |= s.sensor_t - self._in_band >= C.kCoverageSeconds - 1e-12
            else:
                self._in_band = None
        if elapsed < motion.duration:
            return
        if isinstance(motion, Leg):
            self.phase = "settling"
        if not self._at_rest(s):
            self._stable = None
            return
        if self._stable is None:
            self._stable = s.sensor_t
        stable = s.sensor_t - self._stable
        if stable < C.kSettleSeconds:
            return
        if isinstance(motion, Brake):
            self._motion = None
            self.phase = "fault" if self.fault else "stopped_hold"
            return
        if stable < C.kSettleSeconds + C.kHoldSeconds:
            self.phase = "holding"
            return
        self._motion = None
        if self._outbound_id is None:
            self.phase = "endpoint_hold"
            if not self._covered or self._peak > 1.1 * self.speed:
                self._valid = False
                self._reason = "untested"
                self._blocked = True
        else:
            self.phase = "ready"
            if self._valid:
                self._passed.add(self._direction)
                if len(self._passed) == 2 and self._stage + 1 < len(C.kSpeedsRadPerSec):
                    self._stage += 1
                    self._passed.clear()

    def _frame(self, s: Sample, terms: Pair = ZERO) -> Frame:
        volts = (0., sum(terms)) if self.i else (sum(terms), 0.)
        label = f"quasistatic-{self._direction}" if self.phase == "outbound" else "none"
        return Frame(s, self._ref, volts, terms, self.phase, label, self._target_speed,
                     self.fault or self._reason, self._valid, self._leg_id, self._outbound_id)

    def _suppress(self, s: Sample, reason: str) -> Frame:
        self._last = s
        self.fault = self.fault or reason
        self.phase = "suppressed"
        self._motion = None
        self._valid = False
        self._reset |= not s.enabled
        return self._frame(s)

    def tick(self, sample: Sample, *, abort: str = "") -> Frame:
        s = sample
        if self.phase == "disarmed":
            return self._frame(s)
        if self.phase == "suppressed":
            return self._suppress(s, "authority")
        prev, self._last = self._last, s
        unsafe = _unusable(s, prev)
        if unsafe:
            return self._suppress(s, unsafe)
        # A gap breaks both the stopping-delay bound and contiguous speed coverage.
        assert prev is not None
        if max(s.t - prev.t, s.sensor_t - prev.sensor_t) > C.kMaxAgeSeconds + 1e-12:
            return self._suppress(s, "stale")
        reason = self._violation(s, prev) or abort
        if not self._margin(s):
            return self._suppress(s, reason or "reserve")
        elapsed = s.t - self._start
        if self._motion:
            self._ref = self._motion.at(elapsed)
        tracking = self._tracking(s, elapsed)
        if self.phase == "braking" and isinstance(self._motion, Leg):
            self._brake(s)
            elapsed = 0.
        terms = self._model(self.active, s.q[self.i], self._ref, self._kp)
        if not abs(sum(terms)) <= C.kMaxRequestVolts:
            tracking = "saturation"
        if self.fault and tracking:
            return self._suppress(s, tracking)
        if not self.fault and (reason or tracking):
            self.fault = reason or tracking
            self._valid = False
            self._brake(s)
            terms = self._model(self.active, s.q[self.i], self._ref, self._kp)
            if not abs(sum(terms)) <= C.kMaxRequestVolts:
                return self._suppress(s, "saturation")
        else:
            self._advance(s, elapsed)
        return self._frame(s, terms)
