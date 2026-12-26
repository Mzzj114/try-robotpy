"""Offline only. Run with try-sysid e1ced4e; see docs/arm/trajectory-results.md."""

from dataclasses import asdict, replace
import json
import math
from pathlib import Path
from statistics import fmean
import sys
from typing import Sequence
from uuid import UUID

from try_sysid.analysis import analyze
from try_sysid.config import resolve
from try_sysid.models.registry import model_for
from try_sysid.processing import prepare
from try_sysid.validation import replay

if __package__:
    from .arm_audit import audit
else:
    from arm_audit import audit


def choose(records: list[dict]) -> tuple[list[str], list[str]]:
    """Require exactly one reviewed pair at each speed, including holdout."""
    ids = {(r["speed"], r["direction"]): r["id"] for r in records
           if r["accepted"] and r["returned"] and not r["fault"] and r["status"] == "completed"}
    keys = [(s, d) for s in (5, 15, 10) for d in ("forward", "reverse")]
    if (len(records) != 6 or set(ids) != set(keys) or len(set(ids.values())) != 6
            or not all(ids.values())):
        return [], []
    ordered = [ids[k] for k in keys]
    return ordered[:4], ordered[4:]


def config(folder: Path, joint: str, ids: list[str], holdout: bool = False,
           *, hardware: bool = False) -> Path:
    path = folder / (joint + (".replay" if holdout else "") + ".toml")
    text = "" if ids else "# NON-RUNNABLE TEMPLATE: no complete audited set. Keep runs empty.\n"
    text += f'''schema_version = 1
source = "{"hardware" if hardware else "simulation"}"
model = "arm"
unit = "turn"
motor = "{joint}"
'''
    if joint == "shoulder":
        text += 'assumption = "pivot"\n'
    text += f'''
[processing]
median_window = 1

[signals]
state = "sysid-test-state-{joint}"
voltage = "voltage-{joint}-{joint}"
position = "position-shoulder-{joint}"
velocity = "velocity-shoulder-{joint}"
'''
    if joint == "elbow":
        text += 'link2_position = "position-elbow-elbow"\nlink2_velocity = "velocity-elbow-elbow"\n'
    prefix = "../" if hardware else ""
    text += f'\n[[inputs]]\npath = "{prefix}{joint}.wpilog"\nruns = {json.dumps(ids)}\n'
    if joint == "elbow":
        text += "shoulder_deg = 90\n"
    path.write_text(text, encoding="utf8")
    return path


def residual(measured: Sequence[float], predicted: Sequence[float]) -> dict:
    errors = [float(y-x) for x, y in zip(measured[1:], predicted[1:], strict=True)]
    if not errors:
        return dict(passed=False, reason="empty")
    rms = math.sqrt(fmean(x*x for x in measured[1:]))
    rmse = math.sqrt(fmean(x*x for x in errors))
    ratio = rmse/rms if rms else None
    return dict(samples=len(errors), rms=rms, rmse=rmse, bias=fmean(errors),
                ratio=ratio, passed=ratio is not None and ratio <= .2)


def fit_runs(folder: Path, joint: str, records: list[dict], truth: dict | None) -> dict:
    train, held = choose(records)
    path = config(folder, joint, train, hardware=truth is None)
    output = dict(status="inconclusive", recommendations=[], train=train, holdout=held,
                  issues=[], replay={}, delay={}, errors={},
                  gravity="kG1 - kG2" if joint == "shoulder" else "kG_elbow")
    if not train:
        output["reason"] = "need both completed and returned directions at 5, 10 and 15 deg/s"
        return output
    result = analyze(resolve(path))
    gains = result.fit.gains
    output.update(issues=[i.code for i in result.issues], diagnostics=[asdict(i) for i in result.issues],
                  stats=result.fit.stats, analyzer_status=result.status)
    if (result.status != "ok" or not result.fit.usable or gains is None
            or "unresolved_transient" in output["issues"]
            or len(result.runs) != 4 or any(r.excluded for r in result.runs)):
        output["reason"] = "training rejected or unresolved"
        return output
    limits = dict(kS=.05, kV=.05, kA=.10, kG=.10)
    if truth is not None:
        for key in limits:
            error = abs(getattr(gains, key) - truth[key])
            output["errors"][key] = error if key == "kS" else error / abs(truth[key])

    request = resolve(config(folder, joint, held, holdout=True, hardware=truth is None))
    for selection in request.selections:
        run = prepare(selection, request.processing)
        direction = selection.run.label.split("-")[-1]
        if run.excluded or len(run.segments) != 1:
            output["reason"] = "incomplete replay"
            return output
        segment = run.segments[0]
        delayed = segment.volts.copy()
        delayed[1:] = segment.volts[:-1]
        for key, data in (("replay", segment), ("delay", replace(segment, volts=delayed))):
            try:
                prediction = replay(model_for("arm"), data, gains)
                output[key][direction] = residual(segment.v_raw, prediction)
            except ValueError as exc:
                output[key][direction] = dict(passed=False, reason=str(exc))
    scores = output["replay"]
    if (set(scores) == {"forward", "reverse"} and all(s["passed"] for s in scores.values())
            and (truth is None or all(output["errors"][k] <= limit for k, limit in limits.items()))):
        output.update(status="passed", gains={k: getattr(gains, k) for k in limits})
    else:
        output["reason"] = "truth or directional replay gate failed"
    return output


def session_manifests(folder: Path) -> dict:
    owner = json.loads((folder / "session.json").read_text(encoding="utf8"))
    session_id, kp = owner["session_id"], owner["kp"]
    if (not isinstance(session_id, str) or str(UUID(session_id)) != session_id
            or type(kp) not in (int, float) or kp not in (1., .8)):
        raise ValueError("invalid session owner")
    manifests = {}
    for joint in ("elbow", "shoulder"):
        manifest = json.loads((folder / f"{joint}.manifest.json").read_text(encoding="utf8"))
        if (manifest["session_id"] != session_id or manifest["active"] != joint
                or manifest["screen"]["active"] != joint
                or type(manifest["screen"]["kp"]) not in (int, float)
                or manifest["screen"]["kp"] != kp):
            raise ValueError(f"{joint} session or feedback mismatch")
        manifests[joint] = manifest
    return manifests


def evaluate(folder: Path) -> dict:
    report = dict(hardware_ready=False, errors=[], joints={})
    try:
        manifests = session_manifests(folder)
        report.update(session_id=manifests["elbow"]["session_id"], kp=manifests["elbow"]["screen"]["kp"])
    except (OSError, ValueError, KeyError, TypeError) as exc:
        manifests = {}
        report["errors"].append(f"session: {exc}")
    for joint in ("elbow", "shoulder"):
        (folder / f"{joint}.replay.toml").unlink(missing_ok=True)
        if not manifests:
            config(folder, joint, [])
            report["joints"][joint] = dict(status="inconclusive", recommendations=[], train=[],
                                           holdout=[], replay={}, reason=report["errors"][0])
            continue
        try:
            manifest = manifests[joint]
            evidence = audit(folder / f"{joint}.wpilog", joint, manifest)
            result = fit_runs(folder, joint, evidence["runs"], manifest["truth"])
            result.update(evidence, screen=manifest["screen"], stop=manifest["reason"])
        except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
            report["errors"].append(f"{joint}: {exc}")
            result = fit_runs(folder, joint, [], {})
            result["reason"] = str(exc)
        report["joints"][joint] = result
    (folder / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    report = evaluate(Path(sys.argv[1]))
    for joint, result in report["joints"].items():
        print(joint, result["status"], result.get("reason", ""), result.get("stop", ""))
    print("hardware_ready=false")
    sys.exit(int(bool(report["errors"])))
