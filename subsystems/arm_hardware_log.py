"""Single-producer hardware recorder. Only the worker touches storage."""
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from queue import Full, Queue
from threading import Event, Thread
from uuid import uuid4

from constants import ArmConstants
from subsystems.arm_experiment import Frame
from subsystems.arm_hardware import HardwareProfile, Observation
from subsystems.arm_recording import Recording


class HardwareLog:
    def __init__(self, root: Path, profile: HardwareProfile) -> None:
        self.folder = root / str(uuid4())
        self.ready, self.done = Event(), Event()
        self.error = ""
        self.closing = False
        self._queue: Queue[tuple[Frame, Observation, float] | str] = Queue(64)
        self._last: Observation | None = None
        Thread(target=self._write, args=(profile,), daemon=True).start()

    @property
    def healthy(self) -> bool:
        return self.ready.is_set() and not self.error and not self.closing

    def append(self, frame: Frame, obs: Observation, margin: float) -> bool:
        if not self.healthy:
            return False
        try:
            self._queue.put_nowait((frame, obs, margin))
            return True
        except Full:
            self.error = "recording backlog"
            return False

    def finish(self, fault: str, last: Observation | None = None) -> None:
        if not self.closing:
            self.closing = True
            self._last = last
            try:
                self._queue.put_nowait(fault)
            except Full:
                self.error = "recording backlog at close"

    def _write(self, profile: HardwareProfile) -> None:
        log = None
        try:
            self.folder.mkdir(parents=True, exist_ok=False)
            path = self.folder / (profile.joint + ".wpilog")
            log = Recording(path, profile.joint, hardware=True)
            self.ready.set()
            count = 0
            while not self.error:
                item = self._queue.get()
                if isinstance(item, str):
                    if not log.close():
                        raise OSError("log close failed")
                    with path.open("rb") as source:
                        digest = sha256()
                        while chunk := source.read(65536):
                            digest.update(chunk)
                    manifest = dict(source="hardware", session=self.folder.name, joint=profile.joint,
                                    profile=asdict(profile), closed=True, samples=count, fault=item,
                                    can=ArmConstants.kFirstStageMotorIDs + ArmConstants.kSecondStageMotorIDs,
                                    confirmed=True, sha256=digest.hexdigest())
                    if self._last:
                        manifest["last_status"] = [
                            dict(faults=m.faults, sticky_faults=m.sticky_faults, warnings=m.warnings,
                                 sticky_warnings=m.sticky_warnings, reset=m.reset)
                            for m in self._last.motors]
                        manifest["last_read_s"] = self._last.t
                    with (self.folder / "session.json").open("x", encoding="utf8") as out:
                        json.dump(manifest, out, indent=2, allow_nan=False)
                    return
                frame, obs, margin = item
                extra = json.dumps(dict(session=self.folder.name, margin=margin,
                                        motors=[asdict(m) for m in obs.motors]),
                                   allow_nan=False, separators=(",", ":"))
                if frame.sample.t != obs.t or not log.append(frame, obs.applied, hardware=extra):
                    raise OSError("hardware sample write failed")
                count += 1
        except Exception as exc:
            self.error = str(exc) or "writer failed"
        finally:
            if log:
                log.close()
            self.done.set()
