"""Motion references for the home-locked simulation (radians, seconds, volts).

See docs/superpowers/specs/2026-12-25-arm-trajectory-sysid-design.md.
"""

from dataclasses import dataclass
import math

from constants import ArmExperimentConstants as Limits, Joint, Pair


def _finite(*values: float) -> None:
    if not all(map(math.isfinite, values)):
        raise ValueError("Expected finite profile inputs")


@dataclass(frozen=True)
class Qualification:
    active: Joint
    kp: float
    accel: float | None
    trials: tuple[dict, ...]


@dataclass(frozen=True)
class Ref:
    q: float
    v: float
    a: float

    def __post_init__(self) -> None:
        _finite(self.q, self.v, self.a)


def _rise(t: float, duration: float, speed: float, accel: float) -> Ref:
    """Integral, velocity and derivative of a half-cosine velocity rise."""
    phase = math.pi * t / duration
    sine = math.sin(phase)
    return Ref(
        speed / 2 * (t - duration * sine / math.pi),
        speed / 2 * (1 - math.cos(phase)),
        accel * sine,
    )


@dataclass(frozen=True)
class Leg:
    start: float
    end: float
    speed: float
    accel: float

    def __post_init__(self) -> None:
        _finite(self.start, self.end, self.speed, self.accel)
        if self.speed <= 0 or self.accel <= 0:
            raise ValueError("Speed and acceleration must be positive")

    @property
    def peak(self) -> float:
        return min(self.speed, math.sqrt(2 * self.accel * abs(self.end - self.start) / math.pi))

    @property
    def ramp(self) -> float:
        return math.pi * self.peak / (2 * self.accel)

    @property
    def duration(self) -> float:
        return abs(self.end - self.start) / self.peak + self.ramp if self.peak else 0

    def at(self, t: float) -> Ref:
        _finite(t)
        if t <= 0:
            return Ref(self.start, 0, 0)
        remaining = self.duration - t
        if remaining <= 0:
            return Ref(self.end, 0, 0)
        sign = 1 if self.end > self.start else -1
        if t < self.ramp:
            p = _rise(t, self.ramp, self.peak, self.accel)
            return Ref(self.start + sign * p.q, sign * p.v, sign * p.a)
        if remaining < self.ramp:
            p = _rise(remaining, self.ramp, self.peak, self.accel)
            return Ref(self.end - sign * p.q, sign * p.v, -sign * p.a)
        v = sign * self.peak
        return Ref(self.start + v * (t - self.ramp / 2), v, 0)


@dataclass(frozen=True)
class Brake:
    q: float
    v: float
    accel: float

    def __post_init__(self) -> None:
        _finite(self.q, self.v, self.accel)
        if self.accel <= 0:
            raise ValueError("Acceleration must be positive")

    @property
    def duration(self) -> float:
        return math.pi * abs(self.v) / (2 * self.accel)

    def at(self, t: float) -> Ref:
        _finite(t)
        if t <= 0:
            return Ref(self.q, self.v, 0)
        end = self.q + self.v * self.duration / 2
        if t >= self.duration:
            return Ref(end, 0, 0)
        p = _rise(self.duration - t, self.duration, self.v, math.copysign(self.accel, self.v))
        return Ref(end - p.q, p.v, -p.a)


def reserve(v: float, delay: float, accel: float) -> float:
    """Required clearance in the direction of motion, in radians."""
    _finite(v, delay, accel)
    if delay < 0:
        raise ValueError("Negative delay")
    speed = abs(v) + Limits.kMaxAccelRadPerSecSquared * delay
    brake = Brake(0, speed, accel)
    return speed * (delay + brake.duration / 2) + Limits.kStopUncertaintyRadians


def effort(active: Joint, q: float, ref: Ref, kp: float) -> Pair:
    """Separate feedback and rounded nominal feedforward to expose fit bias."""
    _finite(q, kp)
    if active == "shoulder":
        ka, kg, angle = 0.0184, 0.369, q
    elif active == "elbow":
        ka, kg, angle = 0.00232, 0.0855, math.pi / 2 + q
    else:
        raise ValueError("Unknown fixture")
    return kp * (ref.q - q), 1.025 * ref.v + ka * ref.a + kg * math.cos(angle)
