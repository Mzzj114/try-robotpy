"""Exercise hardware-only evidence checks in the analyzer environment."""
from importlib.util import find_spec
from pathlib import Path
import json
import math
from uuid import uuid4

import pytest

if find_spec("try_sysid") is None:
    pytest.skip("use the analyzer interpreter", allow_module_level=True)

from tools.arm_hardware_report import evaluate, select


def test_hardware_report(tmp_path: Path) -> None:
    # Never overwrite an operator's file; each evaluation owns a fresh subfolder.
    (tmp_path / "elbow.toml").write_text("runs = ['old']")
    result = evaluate(tmp_path)
    assert result["errors"] and result["train"] == []
    assert (tmp_path / "elbow.toml").read_text() == "runs = ['old']"
    assert not list(tmp_path.glob("analysis-*/*.toml"))
    (tmp_path / "session.json").write_text(json.dumps(dict(source="simulation")))
    assert evaluate(tmp_path)["errors"]


def test_hardware_selection() -> None:
    from types import SimpleNamespace
    rows = {}
    runs = []
    t = 0
    for n in range(6):
        speed = (5, 10, 15)[n//2]
        label = "quasistatic-" + ("reverse" if n % 2 else "forward")
        runs.append(SimpleNamespace(id=str(n), start_us=t, end_us=t+120000,
                                    label=label, state_channel="sysid-test-state-elbow", gaps=[]))
        for j in range(8):
            rows[t] = {"leg-id": 2*n+1+(j == 7), "outbound-id": 2*n+1 if j == 7 else -1,
                       "phase": "outbound" if j < 6 else "endpoint_hold" if j == 6 else "ready",
                       "label": label if j < 6 else "none", "reason": "", "valid": True,
                       "target-speed": math.radians(speed), "raw-v-elbow": math.radians(
                           (-1)**n*speed if j < 6 else 0),
                       "leg-disposition": "completed" if j >= 6 else "active"}
            t += 20000
    with pytest.raises(ValueError, match="return"):
        select(rows, runs, "elbow")
    rows.pop(max(rows))
    assert not select(rows, runs, "elbow")


def test_measured_hold() -> None:
    from tools.arm_hardware_report import check_hold
    samples = [dict(phase="settling" if n < 13 else "holding" if n < 38 else "ready",
                    **{"sensor-time": n*.02, "raw-q-elbow": math.pi, "raw-v-elbow": 0.})
               for n in range(40)]
    check_hold(samples, "elbow", 180)
    samples[28]["raw-v-elbow"] = math.radians(.3)
    with pytest.raises(ValueError, match="stationary"):
        check_hold(samples, "elbow", 180)


def test_terminal_health() -> None:
    from tools.arm_hardware_report import check_closure
    motor = dict(reset=False, faults=0, sticky_faults=0, warnings=0, sticky_warnings=0)
    manifest = dict(last_status=[motor.copy() for _ in range(6)], last_read_s=1.02)
    check_closure(manifest, 1.)
    manifest["last_status"][5]["reset"] = True
    with pytest.raises(ValueError, match="closure"):
        check_closure(manifest, 1.)


@pytest.mark.parametrize("issue", ["digest", "session", "partial"])
def test_invalid_hardware(tmp_path: Path, issue: str) -> None:
    from hashlib import sha256
    folder = tmp_path / str(uuid4())
    folder.mkdir()
    (folder / "shoulder.wpilog").write_bytes(b"partial")
    manifest = dict(source="hardware", joint="shoulder", fault="", closed=True, samples=1,
                    session=str(uuid4()) if issue == "session" else folder.name,
                    sha256="bad" if issue == "digest" else sha256(b"partial").hexdigest())
    (folder / "session.json").write_text(json.dumps(manifest))
    result = evaluate(folder)
    assert result["errors"] and result["train"] == []
