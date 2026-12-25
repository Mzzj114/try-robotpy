import math
from pathlib import Path
from typing import Any

import pytest
import wpiutil
from wpiutil import log

import subsystems.arm_recording as arm_recording
from constants import ArmConstants, ArmExperimentConstants as C, Joint, Pair, Peaks
from subsystems.arm_experiment import Experiment, Frame, Sample
from subsystems.arm_profile import Leg, Qualification, Ref
from subsystems.arm_recording import Recording

ZERO: Pair = (0.0, 0.0)
HOME: Pair = ArmConstants.kStowPoseRadians
REST = Peaks(ZERO, ZERO, False)


def _frame(
    t: float,
    *,
    q: Pair = HOME,
    v: Pair = ZERO,
    peaks: Peaks = REST,
    enabled: bool = True,
    logging: bool = True,
    authority: bool = True,
    locked: bool = True,
    sensor_t: float | None = None,
    ref: tuple[float, float, float] = (0.0, 0.0, 0.0),
    volts: Pair = ZERO,
    terms: Pair = ZERO,
    phase: str = "ready",
    label: str = "none",
    target_speed: float = 0.0,
    reason: str = "",
    valid: bool = True,
    leg_id: int = 0,
    outbound_id: int | None = None,
) -> Frame:
    sample = Sample(
        t=t,
        sensor_t=t - 0.005 if sensor_t is None else sensor_t,
        q=q,
        v=v,
        peaks=peaks,
        enabled=enabled,
        logging=logging,
        authority=authority,
        locked=locked,
    )
    return Frame(
        sample=sample,
        ref=Ref(*ref),
        volts=volts,
        terms=terms,
        phase=phase,
        label=label,
        target_speed=target_speed,
        reason=reason,
        valid=valid,
        leg_id=leg_id,
        outbound_id=outbound_id,
    )


def _sample(
    t: float,
    q: Pair = HOME,
    v: Pair = ZERO,
    *,
    enabled: bool = True,
    authority: bool = True,
    locked: bool = True,
) -> Sample:
    return Sample(
        t=t,
        sensor_t=t,
        q=q,
        v=v,
        peaks=REST,
        enabled=enabled,
        logging=True,
        authority=authority,
        locked=locked,
    )


def _decode(
    path: Path,
) -> tuple[
    dict[str, list[Any]],
    dict[str, list[int]],
    dict[str, str],
    dict[str, str],
    list[tuple[int, str, Any]],
]:
    reader = log.DataLogReader(str(path))
    assert reader.isValid()
    entries: dict[int, str] = {}
    kinds: dict[str, str] = {}
    metadata: dict[str, str] = {}
    data: dict[str, list[Any]] = {}
    timestamps: dict[str, list[int]] = {}
    records: list[tuple[int, str, Any]] = []
    for record in reader:
        if record.isStart():
            start = record.getStartData()
            entries[start.entry] = start.name
            kinds[start.name] = start.type
            metadata[start.name] = start.metadata
            continue
        if record.isFinish() or record.isSetMetadata():
            continue
        name = entries[record.getEntry()]
        kind = kinds[name]
        if kind == "double":
            value: Any = record.getDouble()
        elif kind == "float":
            value = record.getFloat()
        elif kind == "int64":
            value = record.getInteger()
        elif kind == "boolean":
            value = record.getBoolean()
        elif kind == "string":
            value = record.getString()
        else:
            continue
        timestamp = record.getTimestamp()
        data.setdefault(name, []).append(value)
        timestamps.setdefault(name, []).append(timestamp)
        records.append((timestamp, name, value))
    return data, timestamps, metadata, kinds, records


def _assert_numeric_streams_share_timestamps(
    timestamps: dict[str, list[int]], kinds: dict[str, str], expected: list[int]
) -> None:
    numeric = {"double", "float", "int64", "boolean"}
    checked = 0
    for name, kind in kinds.items():
        if kind in numeric:
            assert timestamps[name] == expected, name
            checked += 1
    assert checked >= 6


def test_round_trip(tmp_path: Path) -> None:
    path = tmp_path / "elbow.wpilog"
    rec = Recording(path, "elbow")
    requested: Pair = (0.0, 0.25)
    applied: Pair = (0.0, -0.12)
    first = _frame(
        0.02,
        q=HOME,
        v=(0.1, -0.3),
        label="quasistatic-reverse",
        phase="outbound",
        volts=requested,
        terms=(-0.05, 0.30),
        ref=(1.7, -0.05, 0.02),
        target_speed=0.05,
        valid=True,
        leg_id=1,
    )
    second = _frame(
        0.04,
        q=HOME,
        v=(0.1, -0.3),
        label="none",
        phase="settling",
        volts=requested,
        terms=(-0.05, 0.30),
        target_speed=0.05,
        valid=True,
        leg_id=1,
    )
    assert rec.append(first, applied)
    assert rec.append(second, applied)
    assert rec.healthy
    assert rec.close()

    data, timestamps, metadata, kinds, records = _decode(path)
    assert data["position-elbow-elbow"][0] == pytest.approx(0.75)
    assert data["velocity-elbow-elbow"][0] == pytest.approx(-0.2 / math.tau)
    assert data["voltage-elbow-elbow"][0] == pytest.approx(-0.12)
    states = data["sysid-test-state-elbow"]
    assert states == ["quasistatic-reverse", "none"]
    assert data["position-shoulder-elbow"][0] == pytest.approx(0.25)
    assert data["velocity-shoulder-elbow"][0] == pytest.approx(0.1 / math.tau)
    assert data["voltage-shoulder-elbow"][0] == pytest.approx(0.0)

    assert metadata["voltage-elbow-elbow"] == "volt"
    assert metadata["voltage-shoulder-elbow"] == "volt"
    assert metadata["position-elbow-elbow"] == "turn"
    assert metadata["position-shoulder-elbow"] == "turn"
    assert metadata["velocity-elbow-elbow"] == "turns_per_second"
    assert metadata["velocity-shoulder-elbow"] == "turns_per_second"
    _assert_numeric_streams_share_timestamps(timestamps, kinds, [20000, 40000])

    assert data["ArmExperiment/requested-elbow"][0] == pytest.approx(0.25)
    assert data["ArmExperiment/requested-shoulder"][0] == pytest.approx(0.0)
    assert data["ArmExperiment/applied-elbow"][0] == pytest.approx(-0.12)
    assert data["ArmExperiment/applied-shoulder"][0] == pytest.approx(0.0)
    assert data["ArmExperiment/feedback"][0] == pytest.approx(-0.05)
    assert data["ArmExperiment/feedforward"][0] == pytest.approx(0.30)
    assert data["ArmExperiment/raw-q-shoulder"][0] == pytest.approx(HOME[0])
    assert data["ArmExperiment/raw-q-elbow"][0] == pytest.approx(HOME[1])
    assert data["ArmExperiment/raw-v-shoulder"][0] == pytest.approx(0.1)
    assert data["ArmExperiment/raw-v-elbow"][0] == pytest.approx(-0.3)
    assert data["ArmExperiment/passive-drift"][0] == pytest.approx(0.0)
    assert data["ArmExperiment/sample-age"][0] == pytest.approx(0.005)
    assert data["ArmExperiment/fresh"] == [True, True]
    assert data["ArmExperiment/profile"] == ["closed_loop_s_curve", "closed_loop_s_curve"]
    assert data["ArmExperiment/phase"][0] == "outbound"
    assert data["ArmExperiment/label"][0] == "quasistatic-reverse"
    assert data["ArmExperiment/target-speed"][0] == pytest.approx(0.05)
    assert data["ArmExperiment/leg-id"] == [1, 1]
    assert data["ArmExperiment/outbound-id"] == [-1, -1]

    for timestamp in (20000, 40000):
        state_index = next(
            index
            for index, (ts, name, _) in enumerate(records)
            if ts == timestamp and name == "sysid-test-state-elbow"
        )
        sample_index = next(
            index
            for index, (ts, name, _) in enumerate(records)
            if ts == timestamp and name == "position-elbow-elbow"
        )
        assert state_index < sample_index


def test_clock_rollback(tmp_path: Path) -> None:
    path = tmp_path / "elbow.wpilog"
    rec = Recording(path, "elbow")
    applied: Pair = (0.0, -0.12)
    newer = _frame(0.04, label="quasistatic-forward", phase="outbound", leg_id=1)
    older_frame = _frame(0.02, label="none", phase="outbound", leg_id=1)
    assert rec.append(newer, applied)
    assert not rec.append(older_frame, applied) and not rec.healthy
    assert not rec.append(_frame(0.06, label="none", phase="outbound", leg_id=1), applied)
    assert not rec.close()

    data, timestamps, metadata, kinds, records = _decode(path)
    assert timestamps["position-elbow-elbow"] == [40000]
    assert data["sysid-test-state-elbow"] == ["quasistatic-forward", "none"]
    _assert_numeric_streams_share_timestamps(timestamps, kinds, [40000])


def test_write_failure(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "elbow.wpilog"
    real_writer = wpiutil.DataLogWriter
    created: list[Any] = []

    class FailingWriter:
        def __init__(self, file_path: str) -> None:
            self.inner = real_writer(file_path)
            self.flushed = 0
            self.stopped = False
            created.append(self)

        def __getattr__(self, name: str) -> Any:
            return getattr(self.inner, name)

        def appendDouble(self, entry: int, value: float, timestamp: int) -> None:
            raise OSError("disk full")

        def flush(self) -> None:
            self.flushed += 1
            self.inner.flush()

        def stop(self) -> None:
            self.stopped = True
            self.inner.stop()

    monkeypatch.setattr(arm_recording, "DataLogWriter", FailingWriter)
    rec = Recording(path, "elbow")
    applied: Pair = (0.0, -0.12)
    assert not rec.append(
        _frame(0.02, label="quasistatic-reverse", phase="outbound", leg_id=1), applied
    )
    assert not rec.healthy
    assert not rec.append(_frame(0.04, label="none", phase="settling", leg_id=1), applied)
    assert not rec.close()
    assert len(created) == 1
    assert created[0].flushed >= 1
    assert created[0].stopped
    data, *_ = _decode(path)
    assert data["sysid-test-state-elbow"][-1] == "none"


def test_duplicate_microseconds(tmp_path: Path) -> None:
    path = tmp_path / "elbow.wpilog"
    rec = Recording(path, "elbow")
    assert rec.append(_frame(0.02), ZERO)
    assert not rec.append(_frame(0.0200004), ZERO)
    assert not rec.healthy
    assert not rec.close()
    data, timestamps, *_ = _decode(path)
    assert timestamps["position-elbow-elbow"] == [20000]
    assert data["sysid-test-state-elbow"] == ["none"]


@pytest.mark.parametrize("t", [0.0, -0.02, float("nan"), float("inf")])
def test_invalid_timestamp(tmp_path: Path, t: float) -> None:
    path = tmp_path / "elbow.wpilog"
    rec = Recording(path, "elbow")
    assert not rec.append(_frame(t), ZERO)
    assert not rec.healthy
    assert not rec.close()


def test_explicit_termination(tmp_path: Path) -> None:
    path = tmp_path / "shoulder.wpilog"
    rec = Recording(path, "shoulder")
    interrupted = _frame(
        0.02,
        label="quasistatic-forward",
        phase="outbound",
        leg_id=1,
    )
    assert rec.append(interrupted, (-0.1, 0.0))
    assert rec.close()
    assert rec.healthy
    data, timestamps, metadata, kinds, records = _decode(path)
    assert data["sysid-test-state-shoulder"] == ["quasistatic-forward", "none"]
    assert timestamps["sysid-test-state-shoulder"][-1] > 20000
    _assert_numeric_streams_share_timestamps(timestamps, kinds, [20000])


def test_folded_shoulder_absolute_link(tmp_path: Path) -> None:
    path = tmp_path / "shoulder.wpilog"
    rec = Recording(path, "shoulder")
    q: Pair = (HOME[0] + 0.1, HOME[1] + 0.01)
    frame = _frame(
        0.02,
        q=q,
        v=(0.1, 0.0),
        label="none",
        phase="endpoint_hold",
        valid=True,
        leg_id=1,
    )
    assert rec.append(frame, (0.42, 0.0))
    assert rec.close()
    data, *_ = _decode(path)
    assert data["position-elbow-shoulder"][0] == pytest.approx((q[0] + q[1]) / math.tau)
    assert data["velocity-elbow-shoulder"][0] == pytest.approx(0.1 / math.tau)
    assert data["position-shoulder-shoulder"][0] == pytest.approx(q[0] / math.tau)
    assert data["velocity-shoulder-shoulder"][0] == pytest.approx(0.1 / math.tau)
    assert data["voltage-shoulder-shoulder"][0] == pytest.approx(0.42)
    assert data["voltage-elbow-shoulder"][0] == pytest.approx(0.0)
    assert data["ArmExperiment/raw-q-elbow"][0] == pytest.approx(q[1])
    assert data["ArmExperiment/raw-v-elbow"][0] == pytest.approx(0.0)
    assert data["ArmExperiment/passive-drift"][0] == pytest.approx(0.01)


def test_multi_leg_file(tmp_path: Path) -> None:
    path = tmp_path / "elbow.wpilog"
    rec = Recording(path, "elbow")
    applied: Pair = (0.0, -0.12)
    frames = [
        _frame(0.02, label="quasistatic-forward", phase="outbound", leg_id=1),
        _frame(0.04, label="quasistatic-forward", phase="outbound", leg_id=1),
        _frame(0.06, label="none", phase="endpoint_hold", valid=True, leg_id=1),
        _frame(0.08, label="none", phase="return", valid=True, leg_id=2, outbound_id=1),
        _frame(0.10, label="none", phase="ready", valid=True, leg_id=2, outbound_id=1),
        _frame(0.12, label="quasistatic-reverse", phase="outbound", leg_id=3),
        _frame(
            0.14,
            label="none",
            phase="braking",
            reason="interrupted",
            valid=False,
            leg_id=3,
        ),
        _frame(
            0.16,
            label="none",
            phase="stopped_hold",
            reason="interrupted",
            valid=False,
            leg_id=3,
        ),
        _frame(0.18, label="quasistatic-forward", phase="outbound", leg_id=4),
        _frame(
            0.20,
            label="none",
            phase="endpoint_hold",
            reason="untested",
            valid=False,
            leg_id=4,
        ),
        _frame(0.22, label="quasistatic-forward", phase="outbound", leg_id=5),
    ]
    for frame in frames:
        assert rec.append(frame, applied)
    assert rec.close()

    data, timestamps, metadata, kinds, records = _decode(path)
    assert data["sysid-test-state-elbow"] == [
        "quasistatic-forward",
        "none",
        "quasistatic-reverse",
        "none",
        "quasistatic-forward",
        "none",
        "quasistatic-forward",
        "none",
    ]
    expected_times = [
        20000,
        40000,
        60000,
        80000,
        100000,
        120000,
        140000,
        160000,
        180000,
        200000,
        220000,
    ]
    _assert_numeric_streams_share_timestamps(timestamps, kinds, expected_times)
    assert data["ArmExperiment/leg-id"] == [1, 1, 1, 2, 2, 3, 3, 3, 4, 4, 5]
    assert data["ArmExperiment/outbound-id"] == [-1, -1, -1, 1, 1, -1, -1, -1, -1, -1, -1]
    dispositions: dict[int, str] = {}
    links: dict[int, int] = {}
    for leg_id, outbound_id, disposition in zip(
        data["ArmExperiment/leg-id"],
        data["ArmExperiment/outbound-id"],
        data["ArmExperiment/leg-disposition"],
    ):
        dispositions[leg_id] = disposition
        links[leg_id] = outbound_id
    assert dispositions == {
        1: "completed",
        2: "completed",
        3: "interrupted",
        4: "invalid",
        5: "active",
    }
    assert links == {1: -1, 2: 1, 3: -1, 4: -1, 5: -1}
    assert data["ArmExperiment/valid"][9] is False
    assert data["ArmExperiment/reason"][9] == "untested"


def test_periodic_flush(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "elbow.wpilog"
    real_writer = wpiutil.DataLogWriter
    created: list[Any] = []

    class TrackingWriter:
        def __init__(self, file_path: str) -> None:
            self.inner = real_writer(file_path)
            self.flushes = 0
            self.stopped = False
            created.append(self)

        def __getattr__(self, name: str) -> Any:
            return getattr(self.inner, name)

        def flush(self) -> None:
            self.flushes += 1
            self.inner.flush()

        def stop(self) -> None:
            self.stopped = True
            self.inner.stop()

    monkeypatch.setattr(arm_recording, "DataLogWriter", TrackingWriter)
    monkeypatch.setattr(arm_recording, "FLUSH_INTERVAL", 2)
    rec = Recording(path, "elbow")
    assert rec.append(_frame(0.02), ZERO)
    assert created[0].flushes == 0
    assert rec.append(_frame(0.04), ZERO)
    assert created[0].flushes == 1
    assert rec.close()
    assert created[0].flushes == 2
    assert created[0].stopped


def test_rearm_preserves_terminal_leg_and_emits_idle_zero(tmp_path: Path) -> None:
    accel = math.radians(20)
    exp = Experiment(Qualification("elbow", 1.0, accel, ()))
    assert exp.arm(_sample(0.0))
    assert exp.press("forward")
    sweep = Leg(HOME[1], C.kUpperTargetsRadians[1], exp.speed, accel)
    n = 0
    endpoint: Frame | None = None
    while endpoint is None:
        n += 1
        t = n * 0.02
        ref = sweep.at(t)
        frame = exp.tick(_sample(t, q=(HOME[0], ref.q), v=(0.0, ref.v)))
        assert not exp.fault
        if frame.phase == "endpoint_hold":
            endpoint = frame
    assert endpoint is not None and endpoint.valid
    assert endpoint.leg_id == 1 and endpoint.outbound_id is None

    exp.release()
    assert exp.press("home")
    return_leg = Leg(endpoint.sample.q[1], HOME[1], exp.speed, accel)
    return_frame: Frame | None = None
    for _ in range(2):
        n += 1
        t = n * 0.02
        ref = return_leg.at(t - endpoint.sample.t)
        frame = exp.tick(_sample(t, q=(HOME[0], ref.q), v=(0.0, ref.v)))
        assert not exp.fault
        return_frame = frame
    assert return_frame is not None and return_frame.phase == "return"
    assert return_frame.leg_id == 2 and return_frame.outbound_id == endpoint.leg_id

    n += 1
    t = n * 0.02
    suppressed = exp.tick(
        _sample(t, q=return_frame.sample.q, v=return_frame.sample.v, enabled=False)
    )
    assert suppressed.phase == "suppressed" and suppressed.reason == "disabled"
    assert suppressed.leg_id == return_frame.leg_id
    assert suppressed.outbound_id == endpoint.leg_id

    n += 1
    t = n * 0.02
    assert exp.arm(_sample(t))
    n += 1
    t = n * 0.02
    ready = exp.tick(_sample(t))
    assert ready.phase == "ready" and not ready.valid
    assert ready.leg_id == 0 and ready.outbound_id is None

    n += 1
    t = n * 0.02
    suppressed_after_arm = exp.tick(_sample(t, enabled=False))
    assert suppressed_after_arm.phase == "suppressed"
    assert suppressed_after_arm.leg_id == 0

    n += 1
    t = n * 0.02
    assert exp.arm(_sample(t))
    n += 1
    t = n * 0.02
    ready_again = exp.tick(_sample(t))
    assert ready_again.phase == "ready" and ready_again.leg_id == 0

    path = tmp_path / "rearm.wpilog"
    rec = Recording(path, "elbow")
    applied: Pair = (0.0, -0.1)
    for frame in (
        endpoint,
        return_frame,
        suppressed,
        ready,
        suppressed_after_arm,
        ready_again,
    ):
        assert rec.append(frame, applied)
    assert rec.close()

    data, *_ = _decode(path)
    dispositions: dict[int, str] = {}
    links: dict[int, int] = {}
    for leg_id, outbound_id, disposition in zip(
        data["ArmExperiment/leg-id"],
        data["ArmExperiment/outbound-id"],
        data["ArmExperiment/leg-disposition"],
    ):
        dispositions[leg_id] = disposition
        links[leg_id] = outbound_id
    assert dispositions[1] == "completed"
    assert dispositions[2] == "suppressed"
    assert links[2] == endpoint.leg_id
    assert dispositions[0] == "none"
    assert links[0] == -1
