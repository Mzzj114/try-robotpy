"""Cross-check closed simulation logs against the independent command manifest."""

from hashlib import sha256
import math
from pathlib import Path
from statistics import fmean

from try_sysid.logs.inventory import inspect_log
from wpiutil.log import DataLogReader


def require(condition: bool, reason: str) -> None:
    if not condition:
        raise ValueError(reason)


def covered(speeds: list[float], target: float) -> bool:
    """Six consecutive 20 ms observations span 100 ms. Speeds are signed °/s."""
    consecutive = longest = 0
    for speed in speeds:
        if abs(speed) > 1.1 * abs(target):
            return False
        consecutive = consecutive + 1 if .9 <= speed/target <= 1.1 else 0
        longest = max(longest, consecutive)
    return longest >= 6


def samples(data: bytes, joint: str, *, hardware: bool = False) -> dict[int, dict]:
    # The analyzer inventory omits integer IDs and boolean health flags.
    entries = {}
    rows = {}
    state = "none"
    last_t = 0
    for record in DataLogReader(data, joint):
        t = record.getTimestamp()
        if record.isStart():
            e = record.getStartData()
            entries[e.entry] = e.name.removeprefix("ArmExperiment/"), e.type
        elif not record.isControl():
            name, kind = entries[record.getEntry()]
            require(t >= last_t, "clock rollback")
            last_t = t
            if name == f"sysid-test-state-{joint}":
                state = record.getString()
                continue
            row = rows.setdefault(t, {"state": state})
            require(name not in row, "duplicate timestamp")
            row[name] = {"string": record.getString, "double": record.getDouble,
                         "boolean": record.getBoolean, "int64": record.getInteger}[kind]()
            require(kind != "double" or math.isfinite(row[name]), "nonfinite sample")
    fields = {name for name, _ in entries.values()} - {f"sysid-test-state-{joint}"}
    require(len(entries) == 43 + hardware and len(fields) == 42 + hardware and rows,
            "missing or duplicate channels")
    previous = None
    for t, row in rows.items():
        require(fields <= row.keys() and row["state"] == row["label"], "partial stream")
        if previous is not None:
            require((10000 <= t-previous <= 30000) if hardware else t-previous == 20000,
                    "lost timestamp")
            if row["leg-id"]:
                require(row["sensor-time"] > rows[previous]["sensor-time"], "stale sensor")
        previous = t
        if hardware:
            for motor in ("shoulder", "elbow"):
                for field in ("speed", "accel"):
                    row[f"peak-{field}-{motor}"] = row[f"estimated-{field}-{motor}"]
            check_sample(row, joint, t)
        elif row["leg-id"]:
            check_sample(row, joint, t)
        else:
            require(row["state"] == "none" and not row["applied-shoulder"]
                    and not row["applied-elbow"], "powered idle")
    if hardware:
        return rows  # Hardware closure is a separate, digest-bound manifest.
    final = rows[last_t]
    require(not final["enabled"] and final["phase"] == "suppressed"
            and state == "none", "missing disable")
    return rows


def check_sample(row: dict, joint: str, t: int) -> None:
    age = row["sample-time"] - row["sensor-time"]
    require(round(row["sample-time"] * 1e6) == t and 0 <= age <= .04 + 1e-12
            and abs(age - row["sample-age"]) < 1e-12, "invalid sample time")
    require(all(row[k] for k in ("enabled", "fresh", "logging", "locked", "authority"))
            and not row["peaks-outside"] and row["profile"] == "closed_loop_s_curve",
            "unhealthy sample")
    q = v = 0.
    for motor, home, span in (("shoulder", 90, 30), ("elbow", 180, 45)):
        angle, speed = row[f"raw-q-{motor}"], row[f"raw-v-{motor}"]
        q += angle
        v += speed
        u = row[f"applied-{motor}"]
        require(row[f"position-{motor}-{joint}"] == q/math.tau
                and row[f"velocity-{motor}-{joint}"] == v/math.tau
                and row[f"voltage-{motor}-{joint}"] == u, "inconsistent analyzer signals")
        require(abs(u) <= 1 and abs(row[f"requested-{motor}"]) <= 1
                and abs(math.degrees(angle)-home) <= span
                and max(abs(speed), abs(row[f"peak-speed-{motor}"])) <= math.radians(20)
                and abs(row[f"peak-accel-{motor}"]) <= math.radians(36), "motion limit")
        if motor != joint:
            drift = angle - math.radians(home)
            require(u == 0 and abs(drift) < math.radians(2)-1e-12
                    and abs(drift-row["passive-drift"]) < 1e-12, "passive motion")


def voltage_errors(rows: list[dict], joint: str, truth: dict) -> dict:
    """Diagnostic only: measured minus truth voltage, centered velocity difference."""
    errors = {"aligned": [], "delay_20ms": []}
    for before, row, after in zip(rows, rows[1:], rows[2:]):
        a = (after[f"raw-v-{joint}"] - before[f"raw-v-{joint}"]) / .04
        angle = math.tau * row[f"position-{joint}-{joint}"]
        expected = (truth["kV"] * row[f"raw-v-{joint}"] + truth["kA"] * a
                    + truth["kG"] * math.cos(angle))
        errors["aligned"].append(row[f"applied-{joint}"] - expected)
        errors["delay_20ms"].append(before[f"applied-{joint}"] - expected)
    return {k: dict(bias_v=fmean(x), rms_v=math.sqrt(fmean(v*v for v in x)))
            for k, x in errors.items()}


def audit(path: Path, joint: str, manifest: dict) -> dict:
    require(joint == manifest["active"] == manifest["screen"]["active"], "wrong fixture")
    if manifest["screen"]["accel"] is None:
        require(not manifest["legs"] and manifest["reason"] and not path.exists(), "bad preflight")
        return dict(runs=[], samples=0)
    data = path.read_bytes()
    require(manifest["closed"] and sha256(data).hexdigest() == manifest["sha256"], "closure/digest")
    inv = inspect_log(path)
    require(bool(inv.runs), "qualified fixture has no outbound run")
    require(not inv.issues and inv.recording.sha256 == manifest["sha256"], "inventory issues")
    rows = samples(data, joint)
    groups = {}
    for t, row in rows.items():
        if leg := row["leg-id"]:
            groups.setdefault(leg, {})[t] = row
    legs = manifest["legs"]
    require(bool(legs) and legs[0]["direction"] == "forward"
            and manifest["attempted"] == [5, 10, 15][:(len(inv.runs)+1)//2],
            "missing or inconsistent outbound attempts")
    require(list(groups) == [r["leg_id"] for r in legs] == list(range(1, len(legs)+1)),
            "unexpected leg IDs")
    previous = 0
    for leg in legs:
        group = groups[leg["leg_id"]]
        final = group[max(group)]
        require(previous < min(group) == leg["start_us"] and leg["final_us"] in group
                and max(group)-min(group) == (len(group)-1)*20000
                and leg["final_us"] - leg["start_us"] == (leg["samples"]-1)*20000
                and final["phase"] == leg["phase"] and final["reason"] == leg["fault"]
                and final["leg-disposition"] == leg["status"], "leg manifest mismatch")
        previous = max(group)
        if leg["direction"] == "home":
            require(group[min(group)]["phase"] == "return"
                    and all(r["state"] == "none" for r in group.values()), "missing home leg")
        for row in group.values():
            require(row["outbound-id"] == (leg["outbound_id"] or -1)
                    and abs(math.degrees(row["target-speed"])-leg["speed"]) < 1e-8,
                    "return link or speed mismatch")
            if leg["status"] == "completed":
                require(row["valid"] and not row["reason"]
                        and row["leg-disposition"] in ("active", "completed"), "invalidated leg")

    seen = set()
    runs = []
    for n, (leg, run) in enumerate(zip(legs[::2], inv.runs, strict=True)):
        direction = ("forward", "reverse")[n % 2]
        require(leg["speed"] == (5, 10, 15)[n//2] and leg["direction"] == direction
                and leg["outbound_id"] is None and run.id == leg["id"]
                and run.start_us == leg["start_us"] and run.end_us == leg["end_us"]
                and run.label == leg["label"] == "quasistatic-" + direction
                and run.state_channel == f"sysid-test-state-{joint}" and not run.gaps,
                "run manifest mismatch")
        sweep = [rows[t] for t in range(run.start_us, run.end_us, 20000)]
        require(all(r["leg-id"] == leg["leg_id"] and r["phase"] == "outbound"
                    and r["state"] == run.label for r in sweep), "incorrect run boundaries")
        signature = tuple((r[f"applied-{joint}"], r[f"raw-q-{joint}"], r[f"raw-v-{joint}"])
                          for r in sweep)
        require(signature not in seen, "duplicate run content")
        seen.add(signature)
        back = legs[2*n+1] if 2*n+1 < len(legs) else None
        returned = bool(back and back["direction"] == "home" and back["phase"] == "ready"
                        and back["outbound_id"] == leg["leg_id"] and back["speed"] == leg["speed"]
                        and back["status"] == "completed" and not back["fault"])
        accepted = (returned and leg["phase"] == "endpoint_hold"
                    and leg["status"] == "completed" and not leg["fault"])
        require(leg["returned"] == returned and leg["accepted"] == accepted, "invalid return credit")
        record = dict(leg)
        if accepted:
            signed_target = leg["speed"] * (1 if direction == "forward" else -1)
            speeds = [math.degrees(r[f"raw-v-{joint}"]) for r in sweep]
            peak = max(r[f"peak-speed-{joint}"] for r in groups[leg["leg_id"]].values())
            require(covered(speeds, signed_target) and peak <= math.radians(1.1*leg["speed"]),
                    "insufficient speed coverage")
            record["voltage_residual"] = voltage_errors(sweep, joint, manifest["truth"])
        runs.append(record)
    return dict(runs=runs, samples=len(rows), sha256=manifest["sha256"],
                max_drift_deg=max(abs(math.degrees(r["passive-drift"])) for r in rows.values()),
                max_applied_v=max(abs(r[f"applied-{joint}"]) for r in rows.values()))
