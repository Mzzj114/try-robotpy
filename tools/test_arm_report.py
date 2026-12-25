"""Run with the sibling analyzer's interpreter."""

import json
import math
from importlib.util import find_spec
from pathlib import Path
from uuid import uuid4

import pytest

if find_spec("try_sysid") is None:
    pytest.skip("use the analyzer interpreter", allow_module_level=True)

from wpiutil import DataLogWriter

from tools.arm_report import choose, evaluate, fit_runs, residual
from tools.arm_audit import audit, check_sample, covered


def pairs() -> list[dict]:
    return [dict(id=f"{speed}{sign}", speed=speed, direction=direction,
                 accepted=True, returned=True, fault="", status="completed")
            for speed in (5, 10, 15)
            for sign, direction in (("+", "forward"), ("-", "reverse"))]


def test_selection() -> None:
    records = pairs()
    assert choose(records) == (["5+", "5-", "15+", "15-"], ["10+", "10-"])
    assert choose(records + records[:1]) == ([], [])
    records[-1]["id"] = "10+"
    assert choose(records) == ([], [])


@pytest.mark.parametrize("bad", [dict(status="active"), dict(fault="interrupted"),
                                 dict(returned=False), dict(accepted=False)])
def test_truncated(bad: dict) -> None:
    records = pairs()
    records[-1].update(bad)
    assert choose(records) == ([], [])


def test_holdout() -> None:
    replay = {"forward": residual([100., 1.], [100., 1.21]),
              "reverse": residual([0., -1.], [0., -1.])}
    assert replay["forward"]["passed"] is False
    assert replay["reverse"]["passed"] is True
    assert not residual([0., 0.], [0., 0.])["passed"]


def test_signed_continuous_coverage() -> None:
    assert covered([-5.] * 6, -5)
    assert not covered([5.] * 6, -5)
    assert not covered([5.] * 5 + [4.] + [5.] * 5, 5)
    assert not covered([5.] * 6 + [5.51], 5)


def synthetic(folder: Path, joint: str, ka: float, bias: float = 0.) -> list[dict]:
    """Known smooth sweeps with an independently specified local inertia."""
    from try_sysid.logs.inventory import inspect_log

    path = folder / f"{joint}.wpilog"
    w = DataLogWriter(str(path))
    state = w.start(f"sysid-test-state-{joint}", "string", "", 1)
    entries = [w.start(f"{field}-{motor}-{joint}", "double", unit, 1)
               for motor in ("shoulder", "elbow")
               for field, unit in (("position", "turn"), ("velocity", "turns_per_second"),
                                   ("voltage", "volt"))]
    records = pairs()
    t = 1
    for row in records:
        w.appendString(state, "quasistatic-" + row["direction"], t)
        peak = math.radians(row["speed"]) * (1 if row["direction"] == "forward" else -1)
        for i in range(201):
            x = i * .02
            h = math.pi / 2
            q = peak * (x - math.sin(h*x)/h) / 2
            v = peak * (1 - math.cos(h*x)) / 2
            a = peak * h * math.sin(h*x) / 2
            if joint == "elbow":
                u = v + ka*a + .2*math.cos(3*h + q) + (bias if row["id"] == "10+" else 0.)
                values = (.25, 0., 0., .75 + q/math.tau, v/math.tau, u)
            else:
                u = v + ka*a + .2*math.cos(h + q)
                values = (.25 + q/math.tau, v/math.tau, u, .75 + q/math.tau, v/math.tau, 0.)
            for entry, value in zip(entries, values):
                w.appendDouble(entry, value, t)
            t += 20000
        w.appendString(state, "none", t)
        t += 20000
    w.flush()
    w.stop()
    for row, run in zip(records, inspect_log(path).runs, strict=True):
        row["id"] = run.id
    return records


@pytest.mark.parametrize("joint", ["shoulder", "elbow"])
def test_qualifying_fit(tmp_path: Path, joint: str) -> None:
    records = synthetic(tmp_path, joint, .15)
    result = fit_runs(tmp_path, joint, records, dict(kV=1., kA=.15, kG=.2, kS=0.))
    assert result["status"] == "passed", result
    assert "missing_tests" in result["issues"]
    assert set(result["delay"]) == {"forward", "reverse"}
    assert all(r["passed"] for r in result["replay"].values())
    json.dumps(result, allow_nan=False)


def test_direction_failure_blocks_result(tmp_path: Path) -> None:
    records = synthetic(tmp_path, "elbow", .15, bias=.04)
    result = fit_runs(tmp_path, "elbow", records, dict(kV=1., kA=.15, kG=.2, kS=0.))
    assert result["replay"]["reverse"]["passed"]
    assert not result["replay"]["forward"]["passed"]
    assert result["status"] == "inconclusive" and "gains" not in result


def test_truth_gate(tmp_path: Path) -> None:
    records = synthetic(tmp_path, "shoulder", .15)
    result = fit_runs(tmp_path, "shoulder", records, dict(kV=1.06, kA=.15, kG=.2, kS=0.))
    assert all(r["passed"] for r in result["replay"].values())
    assert result["errors"]["kV"] > .05 and result["status"] == "inconclusive"


def test_rejected_fit(tmp_path: Path) -> None:
    records = synthetic(tmp_path, "elbow", .002)
    rejected = fit_runs(tmp_path, "elbow", records, dict(kV=1., kA=.002, kG=.2, kS=0.))
    assert rejected["status"] == "inconclusive" and rejected["recommendations"] == []
    assert "unresolved_transient" in rejected["issues"]
    assert not rejected["replay"]


def test_missing_evidence(tmp_path: Path) -> None:
    report = evaluate(tmp_path)
    assert report["hardware_ready"] is False
    assert report["errors"]
    assert "runs = []" in (tmp_path / "elbow.toml").read_text()


@pytest.mark.parametrize("change", ["session_id", "kp", "missing_id"])
def test_mixed_session(tmp_path: Path, change: str, monkeypatch: pytest.MonkeyPatch) -> None:
    owner = dict(session_id=str(uuid4()), kp=1.)
    (tmp_path / "session.json").write_text(json.dumps(owner))
    for joint in ("elbow", "shoulder"):
        manifest = dict(active=joint, session_id=owner["session_id"],
                        screen=dict(active=joint, kp=1., accel=None),
                        legs=[], attempted=[], reason="blocked", truth={})
        if joint == "shoulder":
            if change == "kp":
                manifest["screen"]["kp"] = .8
            elif change == "missing_id":
                del manifest["session_id"]
            else:
                manifest["session_id"] = str(uuid4())
        (tmp_path / f"{joint}.manifest.json").write_text(json.dumps(manifest))
    # Neither recording should even be opened before both identities agree.
    monkeypatch.setattr("tools.arm_report.audit", lambda *_: pytest.fail("mixed session audited"))
    report = evaluate(tmp_path)
    assert report["errors"] and not report["hardware_ready"]
    for joint in ("elbow", "shoulder"):
        assert "runs = []" in (tmp_path / f"{joint}.toml").read_text()
        assert report["joints"][joint]["train"] == []


def test_idle_only(tmp_path: Path) -> None:
    from hashlib import sha256

    path = tmp_path / "elbow.wpilog"
    writer = DataLogWriter(str(path))
    state = writer.start("sysid-test-state-elbow", "string", "", 1)
    writer.appendString(state, "none", 25000)
    writer.flush()
    writer.stop()
    manifest = dict(active="elbow", closed=True, sha256=sha256(path.read_bytes()).hexdigest(),
                    screen=dict(active="elbow", accel=.04), legs=[], attempted=[], reason="")
    with pytest.raises(ValueError, match="outbound"):
        audit(path, "elbow", manifest)
    owner = dict(session_id=str(uuid4()), kp=1.)
    (tmp_path / "session.json").write_text(json.dumps(owner))
    manifest.update(session_id=owner["session_id"], truth={})
    manifest["screen"]["kp"] = 1.
    (tmp_path / "elbow.manifest.json").write_text(json.dumps(manifest))
    blocked = dict(active="shoulder", session_id=owner["session_id"], reason="blocked",
                   screen=dict(active="shoulder", kp=1., accel=None), legs=[], attempted=[], truth={})
    (tmp_path / "shoulder.manifest.json").write_text(json.dumps(blocked))
    report = evaluate(tmp_path)
    assert report["errors"] == ["elbow: qualified fixture has no outbound run"]
    assert report["joints"]["shoulder"]["stop"] == "blocked"


def test_partial_log(tmp_path: Path) -> None:
    from hashlib import sha256

    synthetic(tmp_path, "elbow", .15)
    path = tmp_path / "elbow.wpilog"
    manifest = dict(active="elbow", closed=True, sha256=sha256(path.read_bytes()).hexdigest(),
                    screen=dict(active="elbow", accel=.04))
    with pytest.raises(ValueError, match="channels"):
        audit(path, "elbow", manifest)
    path.write_bytes(path.read_bytes()[:-5])
    with pytest.raises(ValueError, match="digest"):
        audit(path, "elbow", manifest)


@pytest.mark.parametrize("field,value", [
    ("passive-drift", math.radians(2)), ("fresh", False), ("sample-age", .05),
    ("sensor-time", -.2), ("peak-accel-shoulder", math.radians(36.1)),
    ("applied-shoulder", .01), ("position-elbow-elbow", .5),
])
def test_unsafe_stream(field: str, value: float) -> None:
    row = {"passive-drift": 0., "sample-time": .025, "sensor-time": .02, "sample-age": .005,
           "profile": "closed_loop_s_curve", "peaks-outside": False, "leg-id": 1}
    for flag in ("enabled", "authority", "locked", "logging", "fresh"):
        row[flag] = True
    for joint, q, absolute in (("shoulder", math.pi/2, .25), ("elbow", math.pi, .75)):
        row[f"raw-q-{joint}"] = q
        row[f"position-{joint}-elbow"] = absolute
        for name in ("raw-v", "peak-speed", "peak-accel", "applied", "requested"):
            row[f"{name}-{joint}"] = 0.
        for name in ("voltage", "velocity"):
            row[f"{name}-{joint}-elbow"] = 0.
    check_sample(row, "elbow", 25000)
    row[field] = value
    with pytest.raises(ValueError):
        check_sample(row, "elbow", 25000)
