"""Synchronized WPILOG recordings for the home-locked arm experiment.

See docs/superpowers/specs/2026-12-25-arm-trajectory-sysid-design.md.

Traditional analyzer channels carry the ``-{active}`` suffix. Diagnostic
channels live under ``ArmExperiment/`` and use SI units. ``leg-disposition``
is one of ``none``, ``active``, ``completed``, ``invalid``, ``interrupted``,
``fault`` or ``suppressed``; the last row for each ``leg-id`` is its final
disposition, and ``active`` means the leg was unclosed. ``outbound-id`` is
``-1`` unless a return leg is linked to the outbound leg it returns to.
"""

import math
from pathlib import Path

from wpiutil import DataLogWriter

from constants import ArmConstants, ArmExperimentConstants as C, Joint, Pair
from subsystems.arm_experiment import Frame

FLUSH_INTERVAL = 512
PROFILE = "closed_loop_s_curve"
_HOME = ArmConstants.kStowPoseRadians
_DIRECTIONAL = frozenset(("quasistatic-forward", "quasistatic-reverse"))
_DIAG_DOUBLES = (
    ("sample-time", "s"),
    ("sensor-time", "s"),
    ("sample-age", "s"),
    ("raw-q-shoulder", "rad"),
    ("raw-q-elbow", "rad"),
    ("raw-v-shoulder", "rad_per_second"),
    ("raw-v-elbow", "rad_per_second"),
    ("peak-speed-shoulder", "rad_per_second"),
    ("peak-speed-elbow", "rad_per_second"),
    ("peak-accel-shoulder", "rad_per_second_squared"),
    ("peak-accel-elbow", "rad_per_second_squared"),
    ("passive-drift", "rad"),
    ("ref-position", "rad"),
    ("ref-velocity", "rad_per_second"),
    ("ref-acceleration", "rad_per_second_squared"),
    ("requested-shoulder", "volt"),
    ("requested-elbow", "volt"),
    ("applied-shoulder", "volt"),
    ("applied-elbow", "volt"),
    ("feedback", "volt"),
    ("feedforward", "volt"),
    ("target-speed", "rad_per_second"),
)
_DIAG_BOOLEANS = (
    "peaks-outside",
    "enabled",
    "logging",
    "authority",
    "locked",
    "fresh",
    "valid",
)
_DIAG_STRINGS = ("profile", "phase", "label", "reason", "leg-disposition")
_DIAG_INTEGERS = ("leg-id", "outbound-id")


def _state_for(frame: Frame) -> str:
    if frame.phase == "outbound" and frame.label in _DIRECTIONAL:
        return frame.label
    return "none"


def _leg_disposition(frame: Frame) -> str:
    if frame.leg_id == 0:
        return "none"
    if frame.phase in ("endpoint_hold", "ready"):
        return "completed" if frame.valid else "invalid"
    if frame.phase == "fault":
        return "fault"
    if frame.phase == "suppressed":
        return "suppressed"
    if frame.phase in ("braking", "stopped_hold"):
        return "interrupted" if frame.reason == "interrupted" else "invalid"
    return "active"


class Recording:
    """Write paired shoulder/elbow measurements from Frames in one fixture."""

    def __init__(self, path: Path, active: Joint, *, hardware: bool = False) -> None:
        if active not in ("elbow", "shoulder"):
            raise ValueError("Unknown active joint")
        self.active = active
        self._hardware = hardware
        self._i = 1 if active == "elbow" else 0
        self._healthy = True
        self._closed = False
        self._closed_ok = False
        self._last_us = 0
        self._count = 0
        self._state: str | None = None
        self._writer = DataLogWriter(str(path))
        try:
            self._start_entries()
        except Exception:
            self._healthy = False
            try:
                self._writer.stop()
            except Exception:
                pass
            raise

    @property
    def healthy(self) -> bool:
        return self._healthy

    def _start(self, name: str, kind: str, metadata: str = "") -> int:
        return self._writer.start(name, kind, metadata, 1)

    def _start_entries(self) -> None:
        suffix = self.active
        self._state_entry = self._start(f"sysid-test-state-{suffix}", "string")
        self._voltage_entries = (
            self._start(f"voltage-shoulder-{suffix}", "double", "volt"),
            self._start(f"voltage-elbow-{suffix}", "double", "volt"),
        )
        self._position_entries = (
            self._start(f"position-shoulder-{suffix}", "double", "turn"),
            self._start(f"position-elbow-{suffix}", "double", "turn"),
        )
        self._velocity_entries = (
            self._start(f"velocity-shoulder-{suffix}", "double", "turns_per_second"),
            self._start(f"velocity-elbow-{suffix}", "double", "turns_per_second"),
        )
        self._hardware_entry = self._start("ArmExperiment/hardware", "string") if self._hardware else None
        self._diag_doubles = tuple(
            (name, self._start("ArmExperiment/" + (
                name.replace("peak-", "estimated-") if self._hardware else name), "double", unit))
            for name, unit in _DIAG_DOUBLES
        )
        self._diag_booleans = tuple(
            (name, self._start(f"ArmExperiment/{name}", "boolean"))
            for name in _DIAG_BOOLEANS
        )
        self._diag_strings = tuple(
            (name, self._start(f"ArmExperiment/{name}", "string"))
            for name in _DIAG_STRINGS
        )
        self._diag_integers = tuple(
            (name, self._start(f"ArmExperiment/{name}", "int64"))
            for name in _DIAG_INTEGERS
        )

    def append(self, frame: Frame, applied: Pair, *, hardware: str = "") -> bool:
        if self._closed or not self._healthy:
            return False
        sample = frame.sample
        t = sample.t
        if not math.isfinite(t) or t <= 0:
            self._healthy = False
            return False
        timestamp = round(t * 1_000_000)
        if timestamp <= 0 or timestamp <= self._last_us:
            self._healthy = False
            return False

        state = _state_for(frame)
        q1, q2 = sample.q
        v1, v2 = sample.v
        tau = math.tau
        age = t - sample.sensor_t
        fresh = math.isfinite(age) and 0.0 <= age <= C.kMaxAgeSeconds + 1e-12
        drift = sample.q[1 - self._i] - _HOME[1 - self._i]
        doubles = {
            "sample-time": t,
            "sensor-time": sample.sensor_t,
            "sample-age": age,
            "raw-q-shoulder": q1,
            "raw-q-elbow": q2,
            "raw-v-shoulder": v1,
            "raw-v-elbow": v2,
            "peak-speed-shoulder": sample.peaks.speed[0],
            "peak-speed-elbow": sample.peaks.speed[1],
            "peak-accel-shoulder": sample.peaks.accel[0],
            "peak-accel-elbow": sample.peaks.accel[1],
            "passive-drift": drift,
            "ref-position": frame.ref.q,
            "ref-velocity": frame.ref.v,
            "ref-acceleration": frame.ref.a,
            "requested-shoulder": frame.volts[0],
            "requested-elbow": frame.volts[1],
            "applied-shoulder": applied[0],
            "applied-elbow": applied[1],
            "feedback": frame.terms[0],
            "feedforward": frame.terms[1],
            "target-speed": frame.target_speed,
        }
        booleans = {
            "peaks-outside": sample.peaks.outside,
            "enabled": sample.enabled,
            "logging": sample.logging,
            "authority": sample.authority,
            "locked": sample.locked,
            "fresh": fresh,
            "valid": frame.valid,
        }
        strings = {
            "profile": PROFILE,
            "phase": frame.phase,
            "label": frame.label,
            "reason": frame.reason,
            "leg-disposition": _leg_disposition(frame),
        }
        integers = {
            "leg-id": frame.leg_id,
            "outbound-id": -1 if frame.outbound_id is None else frame.outbound_id,
        }
        positions = (q1 / tau, (q1 + q2) / tau)
        velocities = (v1 / tau, (v1 + v2) / tau)

        self._last_us = timestamp
        try:
            if state != self._state:
                self._writer.appendString(self._state_entry, state, timestamp)
                self._state = state
            if self._hardware_entry is not None:
                if not hardware:
                    raise ValueError("missing hardware observation")
                self._writer.appendString(self._hardware_entry, hardware, timestamp)
            for entry, value in zip(self._voltage_entries, applied):
                self._writer.appendDouble(entry, value, timestamp)
            for entry, value in zip(self._position_entries, positions):
                self._writer.appendDouble(entry, value, timestamp)
            for entry, value in zip(self._velocity_entries, velocities):
                self._writer.appendDouble(entry, value, timestamp)
            for name, entry in self._diag_doubles:
                self._writer.appendDouble(entry, doubles[name], timestamp)
            for name, entry in self._diag_booleans:
                self._writer.appendBoolean(entry, booleans[name], timestamp)
            for name, entry in self._diag_strings:
                self._writer.appendString(entry, strings[name], timestamp)
            for name, entry in self._diag_integers:
                self._writer.appendInteger(entry, integers[name], timestamp)
        except Exception:
            self._healthy = False
            return False

        self._count += 1
        if self._count % FLUSH_INTERVAL == 0:
            try:
                self._writer.flush()
            except Exception:
                self._healthy = False
                return False
        return True

    def close(self) -> bool:
        if self._closed:
            return self._closed_ok
        self._closed = True
        if self._state != "none":
            timestamp = max(1, self._last_us + 1)
            try:
                self._writer.appendString(self._state_entry, "none", timestamp)
                self._state = "none"
                self._last_us = timestamp
            except Exception:
                self._healthy = False
        try:
            self._writer.flush()
        except Exception:
            self._healthy = False
        try:
            self._writer.stop()
        except Exception:
            self._healthy = False
        self._closed_ok = self._healthy
        return self._closed_ok
