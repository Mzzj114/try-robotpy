"""Audit one copied roboRIO session with the try-sysid interpreter."""
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
from uuid import UUID, uuid4

from try_sysid.logs.inventory import inspect_log

if __package__:
    from .arm_audit import require, samples
    from .arm_report import fit_runs
else:
    from arm_audit import require, samples
    from arm_report import fit_runs


def select(rows: dict[int, dict], runs: list, joint: str) -> list[dict]:
    """Only a complete ordered set with six linked returns can enter a fit."""
    groups = {}
    for t, row in rows.items():
        if row["leg-id"]:
            groups.setdefault(row["leg-id"], []).append((t, row))
        else:
            require(row["label"] == "none" and row["phase"] == "ready", "unexpected idle")
    if list(groups) != list(range(1, 13)) or len(runs) != 6:
        return []
    selected = []
    for n, run in enumerate(runs):
        leg = 2*n+1
        out, back = groups[leg], groups[leg+1]
        speed = (5, 10, 15)[n//2]
        direction = "reverse" if n % 2 else "forward"
        label = "quasistatic-" + direction
        require(not run.gaps and run.label == label and run.start_us == out[0][0]
                and run.state_channel == "sysid-test-state-" + joint, "inventory mismatch")
        for points, phase, link in ((out, "endpoint_hold", -1), (back, "ready", leg)):
            last = points[-1][1]
            require(last["phase"] == phase and last["leg-disposition"] == "completed"
                    and all(row["valid"] and not row["reason"] and row["outbound-id"] == link
                            and row["leg-disposition"] in ("completed", "active")
                            and math.isclose(row["target-speed"], math.radians(speed))
                            for _, row in points), "interrupted or invalid leg")
        require(all(row["label"] == "none" for _, row in back), "directional return")
        start = None
        covered = False
        require(run.end_us in {t for t, _ in out}, "missing run end")
        for t, row in out:
            active = t < run.end_us
            require(row["label"] == (label if active else "none")
                    and (row["phase"] == "outbound") == active, "bad interval")
            v = math.degrees(row["raw-v-" + joint]) * (-1 if n % 2 else 1)
            require(abs(v) <= 1.1*speed, "excess peak speed")
            if active and .9*speed <= v <= 1.1*speed:
                if start is None:
                    start = t
                covered |= t-start >= 100000
            else:
                start = None
        require(covered, "missing speed dwell")
        selected.append(dict(id=run.id, speed=speed, direction=direction, accepted=True,
                             status="completed", returned=True, fault=""))
    return selected


def audit(folder: Path, manifest: dict) -> list[dict]:
    joint = manifest["joint"]
    require(joint in ("elbow", "shoulder") and manifest["source"] == "hardware"
            and manifest["closed"] is True and not manifest["fault"]
            and str(UUID(manifest["session"])) == folder.name, "invalid session or latched fault")
    path = folder / (joint + ".wpilog")
    data = path.read_bytes()
    require(sha256(data).hexdigest() == manifest["sha256"], "digest mismatch")
    p = manifest["profile"]
    require(p["joint"] == joint and manifest["confirmed"] is True
            and manifest["can"] == list(range(4, 10)), "wrong setup")
    inv = inspect_log(path)
    require(inv.runs and not inv.issues and inv.recording.sha256 == manifest["sha256"],
            "missing or damaged runs")
    rows = samples(data, joint, hardware=True)
    require(len(rows) == manifest["samples"], "missing rows")
    previous = None
    for row in rows.values():
        evidence = json.loads(row["hardware"])
        require(evidence["session"] == folder.name and math.isfinite(evidence["margin"])
                and evidence["margin"] >= 0 and len(evidence["motors"]) == 6, "bad observation")
        for i, m in enumerate(evidence["motors"]):
            stage = "shoulder" if i < 3 else "elbow"
            u = m["duty"]*m["bus"]
            require(all(math.isfinite(m[key]) for key in ("q", "v", "duty", "bus", "current"))
                    and p["min_bus_v"] <= m["bus"] <= 16 and 0 <= m["current"] <= p["current_a"]
                    and abs(u) <= p["voltage_v"] <= 1 and abs(m["v"]) <= math.radians(20)
                    and abs(u-row["applied-"+stage]) <= p["agreement_v"]
                    and (i % 3 or u == row["applied-"+stage] and m["v"] == row["raw-v-"+stage]),
                    "motor readings disagree")
            if previous is not None:
                require(abs(u-previous["requested-"+stage]) <= p["agreement_v"],
                        "measured voltage mismatch")
        previous = row
    return select(rows, inv.runs, joint)


def evaluate(folder: Path) -> dict:
    """Keep reports separate on every invocation; never select the entire log."""
    output = folder / ("analysis-" + str(uuid4()))
    output.mkdir()
    result = dict(status="inconclusive", train=[], errors=[], directory=str(output))
    try:
        manifest = json.loads((folder / "session.json").read_text(encoding="utf8"))
        records = audit(folder, manifest)
        fit = fit_runs(output, manifest["joint"], records, None)
        fit.pop("errors")  # simulation truth only
        result.update(fit)
    except (ValueError, IndexError, OSError, KeyError, TypeError, ArithmeticError) as exc:
        result["errors"].append(str(exc))
    (output / "report.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
    return result


if __name__ == "__main__":
    report = evaluate(Path(sys.argv[1]).resolve())
    print(report["directory"], report["status"], report["errors"] or report.get("reason", ""))
    sys.exit(int(bool(report["errors"])))
