"""Dedicated operator workflow. See docs/arm/hardware-sysid.md before configuring."""
from dataclasses import dataclass
import math

from constants import ArmExperimentConstants as C, Joint, Pair, Peaks
from subsystems.arm_experiment import Experiment, Frame, HOME, Sample, ZERO
from subsystems.arm_profile import Qualification, Ref, reserve


@dataclass(frozen=True)
class HardwareProfile:
    """Immutable commissioning record. Evidence fields reference reviewed test records."""
    joint: Joint
    build: str
    fixture: str
    protection: str
    stopping: str
    electrical: str
    peaks: str
    timing: str
    firmware: str
    current_a: int
    voltage_v: float
    slew_vps: float
    agreement_v: float
    min_bus_v: float
    delay_s: float
    extra_age_s: float
    uncertainty_rad: float
    resolution_rps: float  # radians per second
    accel: float  # verified reference and stop cap, rad/s²
    kp: float
    kv: float
    ka: float
    kg: float

    def blockers(self) -> list[str]:
        missing = [name for name in ("build", "fixture", "protection", "stopping",
                                    "electrical", "peaks", "timing", "firmware")
                   if not isinstance(getattr(self, name), str) or not getattr(self, name).strip()]
        values = (self.voltage_v, self.slew_vps, self.agreement_v, self.min_bus_v,
                  self.delay_s, self.extra_age_s, self.uncertainty_rad, self.resolution_rps,
                  self.accel, self.kp, self.kv, self.ka, self.kg)
        if not all(type(x) in (int, float) and math.isfinite(x) and x > 0 for x in values):
            return missing + ["positive finite limits and gains required"]
        if self.joint not in ("shoulder", "elbow"):
            missing.append("joint")
        if (type(self.current_a) is not int or not 0 < self.current_a <= 40
                or not self.agreement_v < self.voltage_v <= C.kMaxRequestVolts
                or not self.voltage_v < self.min_bus_v <= 12):
            missing.append("electrical limits")
        if (self.delay_s < C.kStopDelaySeconds or self.uncertainty_rad < C.kStopUncertaintyRadians
                or self.accel not in C.kAccelCapsRadPerSecSquared):
            missing.append("stopping limits")
        if self.resolution_rps > C.kStartRadPerSec or self.extra_age_s >= .009:
            missing.append("measurement resolution/age")
        return missing

    def effort(self, joint: Joint, q: float, ref: Ref, kp: float) -> Pair:
        angle = q + math.pi / 2 if joint == "elbow" else q
        return kp * (ref.q - q), self.kv * ref.v + self.ka * ref.a + self.kg * math.cos(angle)


# Empty on purpose. No rig data from simulation qualifies a physical fixture.
PROFILES: dict[Joint, HardwareProfile] = {}


@dataclass(frozen=True)
class Motor:
    q: float  # continuous encoder position before manual reference, rad
    v: float
    duty: float
    bus: float
    current: float
    faults: int = 0
    sticky_faults: int = 0
    warnings: int = 0
    sticky_warnings: int = 0
    reset: bool = False

    @property
    def volts(self) -> float:
        return self.duty * self.bus


@dataclass(frozen=True)
class Observation:
    t: float
    sensor_t: float  # conservative lower time bound, not a device timestamp
    motors: tuple[Motor, ...]  # CAN 4 through 9

    @property
    def applied(self) -> Pair:
        return self.motors[0].volts, self.motors[3].volts


@dataclass(frozen=True)
class Controls:
    mode: str
    action: str = ""
    buttons: tuple[str, ...] = ()
    connected: bool = True
    healthy: bool = True
    logging: bool = True


class HardwareSession:
    """One startup. No implicit homing, automatic retry or software fault reset."""

    def __init__(self, profiles: dict[Joint, HardwareProfile]) -> None:
        self.profiles = dict(profiles)
        self.joint: Joint | None = None
        self.profile: HardwareProfile | None = None
        self.controller: Experiment | None = None
        self.frame: Frame | None = None
        self.fault = ""
        self.message = "Disabled: select the moving joint"
        self._reference: tuple[float, ...] = ()
        self._stable: Observation | None = None
        self._last: Observation | None = None
        self._mode = ""
        self._verified = False
        self._held: tuple[str, ...] = ()
        self.q = self.v = self.a = ZERO
        self.margin = 0.
        self._sent = ZERO
        self._direction = "forward"

    @property
    def confirmed(self) -> bool:
        return bool(self._reference)

    @property
    def armed(self) -> bool:
        return self.controller is not None and not self.fault

    def inhibit(self, reason: str = "") -> Pair:
        self.fault = self.fault or reason
        self.message = self.fault or "Disabled: verify home again"
        self._reference = ()
        self.controller = self._stable = None
        self._verified = False
        self._sent = ZERO
        return ZERO

    def _check(self, obs: Observation, dt: float, disabled: bool) -> str:
        p = self.profile
        if (len(obs.motors) != 6 or not math.isfinite(obs.t)
                or not 0 <= obs.t-obs.sensor_t <= C.kMaxAgeSeconds
                or not 0 < dt <= C.kMaxAgeSeconds
                or self._last and obs.sensor_t <= self._last.sensor_t):
            return "stale or missing samples"
        accel = []
        for n, m in enumerate(obs.motors):
            if m.faults or m.sticky_faults or m.warnings or m.sticky_warnings or m.reset:
                return f"CAN {n+4} fault, warning or reset"
            if (not all(map(math.isfinite, (m.q, m.v, m.duty, m.bus, m.current)))
                    or not 0 < m.bus <= 16 or abs(m.duty) > 1 or m.current < 0):
                return "invalid motor reading"
            # Even the earliest previous position and latest new one must be
            # reachable at the speed ceiling. A shared encoder jump can agree.
            if self._last and len(self._last.motors) == 6:
                travel = C.kMaxSpeedRadPerSec * (obs.t - self._last.sensor_t)
                if abs(m.q-self._last.motors[n].q) > travel + 1e-12:
                    return f"CAN {n+4} position jump"
            a = (m.v-self._last.motors[n].v)/dt if self._last else 0.
            accel.append(a)
            if abs(m.v) > C.kMaxSpeedRadPerSec or abs(a) > C.kMaxAccelRadPerSecSquared:
                return "motion limit"
            lead = 3 * (n // 3)
            passive = (n < 3) == (self.joint == "elbow")
            if (passive or self.controller is None) and m.duty != 0:
                return f"CAN {n+4} unexpected output"
            if self.confirmed:
                delta = m.q-self._reference[n]
                if (abs(delta - (obs.motors[lead].q-self._reference[lead])) > C.kToleranceRadians
                        or abs(m.v-obs.motors[lead].v) > C.kOpposingRadPerSec):
                    return "encoder disagreement"
                if passive and abs(delta) >= C.kPassiveDriftRadians:
                    return "fixture drift"
            if p:
                if m.current > p.current_a or m.bus < p.min_bus_v or abs(m.volts) > p.voltage_v:
                    return "current or voltage limit"
                # Disable may already have removed the previous holding request.
                if disabled and m.duty == 0:
                    continue
                if (abs(m.volts-obs.motors[lead].volts) > p.agreement_v
                        or abs(m.volts-self._sent[n//3]) > p.agreement_v):
                    return "applied voltage disagreement"
        self.v = obs.motors[0].v, obs.motors[3].v
        self.a = accel[0], accel[3]
        if self.confirmed:
            self.q = (HOME[0]+obs.motors[0].q-self._reference[0],
                      HOME[1]+obs.motors[3].q-self._reference[3])
        return ""

    def _stationary(self, obs: Observation, c: Controls) -> bool:
        if self._stable is None:
            self._stable = obs
        origin = self._reference or tuple(m.q for m in self._stable.motors)
        if any(abs(m.v) > C.kStartRadPerSec or abs(m.q-q) > C.kToleranceRadians
               for m, q in zip(obs.motors, origin)):
            self.inhibit()
            self.message = "Movement: recheck marks and restraint"
            return False
        if obs.t-self._stable.t < 1:
            self.message = "Wait 1 s at rest"
            return False
        if c.mode == "disabled":
            if self.confirmed:
                self._verified = True
                self.message = "Home verified; check blockers before Teleop"
            elif c.action == "confirm" and not c.buttons:
                self._reference = tuple(m.q for m in obs.motors)
                self.q = HOME
                self._stable = None
                self.message = "Checking relative references"
            else:
                self.message = "Confirm physical home and restraint"
            return False
        if not self._verified:
            self.message = "Disable and verify home"
            return False
        self.message = "Release controls; click Start Arm Characterization"
        return bool(self.profile and c.action == "arm" and not c.buttons and not self._held
                    and c.logging)

    def tick(self, obs: Observation, c: Controls) -> Pair:
        if self.fault and not self.controller:
            return ZERO
        dt = obs.t-self._last.t if self._last else .02
        bad = self._check(obs, dt, c.mode == "disabled")
        self._last = obs if len(obs.motors) == 6 else None
        if c.mode not in ("disabled", "teleop") or not c.healthy or not c.connected or bad:
            reason = bad or "controller, mode or device unavailable"
            if self.confirmed or self.controller:
                return self.inhibit(reason)
            self.inhibit()
            self.message = reason
            return ZERO
        if c.mode != self._mode:
            self._mode = c.mode
            self._stable = None
            if c.mode == "disabled" or not self._verified:
                self.inhibit()
        if c.mode == "disabled" and c.action in ("elbow", "shoulder"):
            self.inhibit()
            self.joint = c.action
            p = self.profiles.get(self.joint)
            self.profile = p if p and not p.blockers() and p.joint == self.joint else None
            self.frame = None
        if not self.joint or self.fault and not self.controller:
            return ZERO
        old = self._held
        if not self.controller:
            can_start = self._stationary(obs, c)
            self._held = c.buttons
            if not can_start:
                return ZERO
        p = self.profile
        assert p is not None
        i = int(self.joint == "elbow")
        q, v = self.q[i], self.v[i]
        room = min(q-C.kMinRadians[i], C.kMaxRadians[i]-q)
        if v:
            room = C.kMaxRadians[i]-q if v > 0 else q-C.kMinRadians[i]
        self.margin = (room - reserve(v, p.delay_s, p.accel)
                       - (p.uncertainty_rad-C.kStopUncertaintyRadians))
        if self.margin < 0:
            return self.inhibit("insufficient stopping margin")
        peaks = Peaks((abs(self.v[0]), abs(self.v[1])), (abs(self.a[0]), abs(self.a[1])), False)
        sample = Sample(obs.t, obs.sensor_t, self.q, self.v, peaks, True, c.logging, True, True)
        if self.controller is None:
            self.frame = None
            self.controller = Experiment(Qualification(self.joint, p.kp, p.accel, ()), model=p.effort)
            self._direction = "forward"
            if not self.controller.arm(sample):
                return self.inhibit("arm rejected")
            self.message = "Ready: hold RB"
            return ZERO
        exp = self.controller
        self._held = c.buttons
        abort = ""
        if "abort" in c.buttons or len(c.buttons) > 1 or (old and c.buttons and old != c.buttons):
            abort = "operator abort or overlapping buttons"
        if old and not c.buttons:
            exp.release()
        before = exp.phase
        f = self.frame = exp.tick(sample, abort=abort)
        if f.phase == "ready" and before != "ready" and f.valid:
            self._direction = "reverse" if self._direction == "forward" else "forward"
            if self._direction == "forward" and f.target_speed == C.kSpeedsRadPerSec[-1]:
                self._direction = "done"
        if f.phase == "ready" and f.reason:
            self._direction = "done"
        if exp.fault:
            self.fault = self.fault or exp.fault
        if (abs(f.volts[i]) > p.voltage_v or abs(f.volts[i]-self._sent[i]) > p.slew_vps*dt
                or f.phase == "suppressed"):
            return self.inhibit("output or slew limit")
        self._sent = f.volts
        if (not old and len(c.buttons) == 1 and not self.fault and before == f.phase
                and all(abs(m.v) <= C.kStartRadPerSec for m in obs.motors)):
            move = c.buttons[0]
            if move in ("home", self._direction) and move != "done":
                exp.press(move)
        self.message = self.fault or self._prompt(exp)
        return self._sent

    def _prompt(self, exp: Experiment) -> str:
        if exp.phase in ("endpoint_hold", "stopped_hold"):
            return "Release; hold D-pad up for home"
        if exp.phase == "ready":
            return {"forward": "Release; hold RB", "reverse": "Release; hold LB",
                    "done": "Finished: disable and save log"}[self._direction]
        return "Wait for controlled stop" if exp.phase == "braking" else "Keep holding through settle"
