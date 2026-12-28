"""Robot-side debug agent servicing JSON requests over NetworkTables.

Drop this file onto the robot (or import it from ``robot.py``) and construct it
once::

    agent = DebugAgent(robot, token=os.environ.get("NT_DEBUG_TOKEN"))
    # at the end of robotPeriodic():
    agent.periodic()

The client writes a JSON request to ``<prefix>/Req``; ``periodic()`` services at
most one pending request and publishes the JSON response on ``<prefix>/Resp``
while advancing ``<prefix>/Beat`` and ``<prefix>/LoopMs``. While a request is
being handled, ``<prefix>/ActiveRequest`` holds its id and is empty otherwise;
a matching retained marker shows that handling began. The heartbeat alone
cannot distinguish a long request from a blocked loop.

Protocol
--------
Request:  ``{"id": str, "op": str, "token": str | null, "args": {...}}``
Response: ``{"id", "op", "state", "duration_ms", ...op fields}`` where
``state`` is ``"ok"`` or ``"error"``. Errors carry a machine-readable ``error``
code and a human ``message``. Request ids are identity, not ordering: any id
that has not been seen in the last 32 requests executes.

Ops implemented here
--------------------
``status``  agent/robot state. Token-exempt.
``run``     compile and execute Python in a persistent namespace, capturing
            stdout/stderr and clipping each of result/stdout/stderr to 8 KB.
            ``clear_logs`` drains the log ring into ``logs`` before executing,
            so the previous output is returned without hiding this run's own.
``logs``    recent runtime log records (guarded exceptions, captured output).
``inspect`` repr/signature/doc/members of a live object in the namespace.

``run`` can take the robot down: it executes arbitrary Python on the robot.
It is a test/debug feature. See the design doc.

Runtime guard
-------------
``__init__`` wraps the robot class's ``robotPeriodic`` and each mode's
``*Init``/``*Periodic`` so an exception is recorded in the log ring and
swallowed instead of killing the loop. ``robotPeriodic`` also services a
pending request when it raises before its usual ``periodic()`` call, so the
channel keeps answering.
``DebugAgent(..., swallow=False)`` records and re-raises instead.

This file must stay importable as a plain module on the robot: it imports only
the standard library plus ``ntcore`` (and, lazily, ``wpilib``/``commands2`` when
present). It must never import ``nt_mcp_server``.
"""

from __future__ import annotations

import builtins
import contextlib
import functools
import hashlib
import hmac
import importlib
import inspect
import io
import json
import linecache
import math
import os
import platform
import sys
import time
import traceback
import types
from collections import deque
from collections.abc import Callable, Iterator
from typing import Any

import ntcore

AGENT_VERSION = "1.0"

# Bounded output: each of result/stdout/stderr is clipped to this many chars.
OUTPUT_LIMIT = 8 * 1024
TRACEBACK_LIMIT = 8 * 1024

# Recent request ids kept for duplicate detection. Ids are identity, not order.
RECENT_ID_LIMIT = 32

# Runtime log ring: 200 records, each clipped to this many characters.
LOG_LIMIT = 200
LOG_TEXT_LIMIT = 2 * 1024

# Robot-callbacks wrapped by ``__init__`` so an exception is recorded, not
# propagated. Only the ones the robot class actually defines are touched.
LOOP_METHOD_NAMES = (
    "robotPeriodic",
    "disabledInit",
    "disabledPeriodic",
    "autonomousInit",
    "autonomousPeriodic",
    "teleopInit",
    "teleopPeriodic",
    "testInit",
    "testPeriodic",
)

# Marker on guard wrappers. It makes installing the loop guard idempotent: a
# class shared by several agents keeps exactly one guard layer.
GUARD_ATTRIBUTE = "__debug_agent_guard__"

# Ops that need no token even when one is configured.
TOKEN_EXEMPT_OPS = frozenset({"status"})

_RUN_FILENAME = "<debug-run>"

# Sentinel recorded in the undo history for a name the patch created.
_MISSING = object()

TEST_WARNING = (
    "nt-debug-agent: debug channel enabled. This channel executes arbitrary "
    "Python on the robot; it is for testing only. Construct DebugAgent(..., "
    "enabled=False) for competition builds."
)


class _RequestError(Exception):
    """An invalid request; reported to the client as a structured error."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


def _clip(text: str | None, limit: int = OUTPUT_LIMIT) -> tuple[str | None, bool]:
    """Clip ``text`` to ``limit`` characters, reporting whether it was cut."""
    if text is None:
        return None, False
    if len(text) <= limit:
        return text, False
    marker = f"... [truncated, {len(text)} chars total]"
    if len(marker) < limit:
        return text[: limit - len(marker)] + marker, True
    return text[:limit], True


def _elapsed_ms(started: float) -> float:
    return round((time.perf_counter() - started) * 1000.0, 3)


def _format_exception(exc: BaseException) -> str:
    return "".join(traceback.format_exception(type(exc), exc, exc.__traceback__))


class DebugAgent:
    """Serviced from the robot loop; answers JSON requests over NT4.

    ``enabled=False`` installs nothing and publishes nothing: ``periodic()``
    returns immediately and no loop method is touched. ``token`` (when set)
    is required for every op except ``status``. ``capture_stdout`` controls
    whether ``run`` redirects output; ``swallow`` is used by the runtime guard
    and both are reported in ``status``.
    """

    def __init__(
        self,
        robot: Any,
        *,
        enabled: bool = True,
        token: str | None = None,
        swallow: bool = True,
        capture_stdout: bool = True,
        prefix: str = "/Debug",
        nt_instance: Any = None,
    ) -> None:
        self._robot = robot
        self._enabled = bool(enabled)
        self._token = str(token) if token else None
        self._swallow = bool(swallow)
        self._capture_stdout = bool(capture_stdout)
        trimmed_prefix = str(prefix).strip("/")
        self._prefix = f"/{trimmed_prefix}" if trimmed_prefix else ""

        self._nt = (
            nt_instance
            if nt_instance is not None
            else ntcore.NetworkTableInstance.getDefault()
        )

        # Request transport state. With the agent disabled nothing is created.
        self._req_entry: Any = None
        self._resp_entry: Any = None
        self._beat_entry: Any = None
        self._loop_ms_entry: Any = None
        self._active_entry: Any = None
        self._beat = 0.0
        self._last_raw: str | None = None
        self._last_loop_ms = 0.0
        if self._enabled:
            self._req_entry = self._entry("Req")
            self._resp_entry = self._entry("Resp")
            self._beat_entry = self._entry("Beat")
            self._loop_ms_entry = self._entry("LoopMs")
            self._active_entry = self._entry("ActiveRequest")
            # An enabled agent always publishes the marker, empty between
            # requests, so a client can tell "no request in flight" from "an
            # older agent that does not publish this topic at all".
            self._active_entry.setString("")

        # Request bookkeeping: ids are identity, not ordering.
        self._recent_ids: deque[str] = deque(maxlen=RECENT_ID_LIMIT)
        self._recent_id_set: set[str] = set()
        self._busy = False
        # Counts periodic() entries so robotPeriodic's guard services an
        # exception path only when the loop body did not already run it.
        self._service_count = 0

        # Filled by ``_install_loop_guards`` below.
        self._wrapped_loop_methods: list[str] = []

        # Runtime log ring. ``_log_keys`` runs parallel to ``_log_ring`` and
        # holds the coalescing key of error records (None for other kinds).
        self._log_ring: deque[dict[str, Any]] = deque(maxlen=LOG_LIMIT)
        self._log_keys: deque[tuple[str, str] | None] = deque()
        self._log_index: dict[tuple[str, str], dict[str, Any]] = {}
        self._log_next_seq = 1

        self._started_monotonic = time.monotonic()
        self._namespace: dict[str, Any] = self._build_namespace()

        self._ops: dict[str, Callable[[dict[str, Any]], dict[str, Any]]] = {
            "status": self._op_status,
            "run": self._op_run,
            "logs": self._op_logs,
            "inspect": self._op_inspect,
        }

        # Installed last: the guard closes over the ring above, and a robot with
        # none of the loop callbacks (a stub in a test) simply gets none.
        self._wrapped_loop_methods = self._install_loop_guards()

        if self._enabled:
            print(TEST_WARNING, file=sys.stderr)

    # -- setup -------------------------------------------------------------

    def _entry(self, name: str) -> Any:
        return self._nt.getEntry(f"{self._prefix}/{name}")

    def _build_namespace(self) -> dict[str, Any]:
        """Seed the persistent ``run`` namespace without failing on absences."""
        namespace: dict[str, Any] = {
            "__builtins__": builtins,
            "robot": self._robot,
            "math": math,
            "time": time,
        }
        for module_name in ("wpilib", "commands2", "ntcore"):
            module = self._import_optional(module_name)
            if module is not None:
                namespace[module_name] = module
        for module_name, module in self._project_modules():
            namespace.setdefault(module_name, module)
        return namespace

    @staticmethod
    def _import_optional(module_name: str) -> Any:
        try:
            return importlib.import_module(module_name)
        except Exception:
            return None

    def _robot_directory(self) -> str | None:
        robot_module = sys.modules.get(type(self._robot).__module__)
        filename = getattr(robot_module, "__file__", None)
        if not filename:
            return None
        try:
            return os.path.dirname(os.path.abspath(filename))
        except (OSError, ValueError):
            return None

    def _project_modules(self) -> Iterator[tuple[str, Any]]:
        """Top-level modules loaded from the robot's own project directory."""
        directory = self._robot_directory()
        if directory is None:
            return
        for module_name, module in list(sys.modules.items()):
            if "." in module_name or module is None:
                continue
            filename = getattr(module, "__file__", None)
            if not filename:
                continue
            try:
                if os.path.dirname(os.path.abspath(filename)) != directory:
                    continue
            except (OSError, ValueError):
                continue
            yield module_name, module

    # -- robot loop --------------------------------------------------------

    def periodic(self) -> None:
        """Service at most one pending request, then publish loop telemetry."""
        if not self._enabled:
            return
        self._service_count += 1
        started = time.perf_counter()
        try:
            self._service_once()
            self._beat += 1.0
            self._last_loop_ms = _elapsed_ms(started)
            self._beat_entry.setDouble(self._beat)
            self._loop_ms_entry.setDouble(self._last_loop_ms)
        except Exception as exc:  # never let the debug channel kill the loop
            print(
                f"nt-debug-agent: periodic failed: {type(exc).__name__}: {exc}",
                file=sys.stderr,
            )

    def _service_once(self) -> None:
        value = self._req_entry.getValue()
        if not value.isValid():
            return
        raw = value.getString()
        if not raw or raw == self._last_raw:
            return
        self._last_raw = raw

        try:
            request = json.loads(raw)
        except (TypeError, ValueError):
            self._publish(
                self._error_payload(
                    None, None, "invalid_request", "request was not valid JSON"
                )
            )
            return

        if not isinstance(request, dict):
            self._publish(
                self._error_payload(
                    None, None, "invalid_request", "request must be a JSON object"
                )
            )
            return

        # Retain the request id through response publication. An exact id match
        # shows handling began; the client's retained snapshot can lag.
        request_id = request.get("id")
        active = request_id if isinstance(request_id, str) and request_id else None
        if active is not None:
            self._active_entry.setString(active)
        try:
            self._publish(self._handle_request(request))
        finally:
            if active is not None:
                self._active_entry.setString("")

    def _publish(self, response: dict[str, Any]) -> None:
        try:
            payload = json.dumps(response, default=str)
        except (TypeError, ValueError) as exc:  # pragma: no cover - defensive
            payload = json.dumps(
                self._error_payload(
                    response.get("id"),
                    response.get("op"),
                    "internal_error",
                    f"response was not serializable: {type(exc).__name__}: {exc}",
                )
            )
        self._resp_entry.setString(payload)

    # -- request handling --------------------------------------------------

    def _handle_request(self, request: dict) -> dict:
        """Validate, dedupe, authorize, and dispatch one request. No NT."""
        started = time.perf_counter()
        if not isinstance(request, dict):
            return self._error_payload(
                None, None, "invalid_request", "request must be a JSON object", started
            )

        request_id = request.get("id")
        op = request.get("op")
        args = request.get("args")
        if args is None:
            args = {}

        if not isinstance(request_id, str) or not request_id:
            return self._error_payload(
                None,
                op if isinstance(op, str) else None,
                "invalid_request",
                "'id' must be a non-empty string",
                started,
            )
        if not isinstance(op, str) or not op:
            return self._error_payload(
                request_id,
                None,
                "invalid_request",
                "'op' must be a non-empty string",
                started,
            )
        if not isinstance(args, dict):
            return self._error_payload(
                request_id, op, "invalid_request", "'args' must be an object", started
            )

        if request_id in self._recent_id_set:
            return self._error_payload(
                request_id,
                op,
                "duplicate_request_id",
                f"request id {request_id!r} was already executed",
                started,
            )

        if op not in TOKEN_EXEMPT_OPS and not self._token_ok(request):
            return self._error_payload(
                request_id,
                op,
                "unauthorized",
                "a valid token is required for this op",
                started,
            )

        if self._busy:
            return self._error_payload(
                request_id,
                op,
                "busy",
                "a previous request is still executing",
                started,
            )

        handler = self._ops.get(op)
        if handler is None:
            response = self._error_payload(
                request_id, op, "unknown_op", f"unknown op {op!r}", started
            )
            response["available_ops"] = sorted(self._ops)
            return response

        self._remember_id(request_id)
        self._busy = True
        try:
            result = handler(args)
        except _RequestError as exc:
            return self._error_payload(request_id, op, exc.code, exc.message, started)
        except Exception as exc:
            return self._error_payload(
                request_id,
                op,
                "internal_error",
                f"{type(exc).__name__}: {exc}",
                started,
            )
        finally:
            self._busy = False

        response: dict[str, Any] = {
            "id": request_id,
            "op": op,
            "state": "ok",
            "ok": True,
        }
        if isinstance(result, dict):
            response.update(result)
        response.setdefault("duration_ms", _elapsed_ms(started))
        return response

    def _remember_id(self, request_id: str) -> None:
        if len(self._recent_ids) == self._recent_ids.maxlen:
            self._recent_id_set.discard(self._recent_ids.popleft())
        self._recent_ids.append(request_id)
        self._recent_id_set.add(request_id)

    def _token_ok(self, request: dict) -> bool:
        if self._token is None:
            return True
        supplied = request.get("token")
        return isinstance(supplied, str) and hmac.compare_digest(supplied, self._token)

    def _error_payload(
        self,
        request_id: str | None,
        op: str | None,
        code: str,
        message: str,
        started: float | None = None,
    ) -> dict[str, Any]:
        duration_ms = _elapsed_ms(started) if started is not None else 0.0
        return {
            "id": request_id,
            "op": op,
            "state": "error",
            "ok": False,
            "error": code,
            "message": message,
            "duration_ms": duration_ms,
        }

    # -- ops ---------------------------------------------------------------

    def _op_status(self, args: dict[str, Any]) -> dict[str, Any]:
        return self._status()

    def _op_run(self, args: dict[str, Any]) -> dict[str, Any]:
        code = args.get("code")
        if not isinstance(code, str) or not code.strip():
            raise _RequestError("invalid_args", "'code' must be a non-empty string")
        mode = args.get("mode", "auto")
        if mode is None:
            mode = "auto"
        if mode not in ("auto", "eval", "exec"):
            raise _RequestError(
                "invalid_args", "'mode' must be one of 'auto', 'eval', 'exec'"
            )
        clear_logs = args.get("clear_logs", False)
        if not isinstance(clear_logs, bool):
            raise _RequestError("invalid_args", "'clear_logs' must be a boolean")
        return self._run(code, mode, clear_logs=clear_logs)

    def _op_logs(self, args: dict[str, Any]) -> dict[str, Any]:
        limit = args.get("limit", 50)
        if limit is None:
            limit = 50
        if isinstance(limit, bool) or not isinstance(limit, int):
            raise _RequestError("invalid_args", "'limit' must be an integer")
        if limit < 1:
            raise _RequestError("invalid_args", "'limit' must be a positive integer")
        since = args.get("since")
        if since is not None and (
            isinstance(since, bool) or not isinstance(since, int)
        ):
            raise _RequestError(
                "invalid_args", "'since' must be an integer record seq"
            )
        clear = args.get("clear", False)
        if not isinstance(clear, bool):
            raise _RequestError("invalid_args", "'clear' must be a boolean")
        return self._logs(limit=limit, since=since, clear=clear)

    def _op_inspect(self, args: dict[str, Any]) -> dict[str, Any]:
        target = args.get("target")
        if not isinstance(target, str) or not target.strip():
            raise _RequestError("invalid_args", "'target' must be a non-empty string")
        members = args.get("members", False)
        if not isinstance(members, bool):
            raise _RequestError("invalid_args", "'members' must be a boolean")
        result = self._inspect(target.strip(), members=members)
        # ``_inspect`` returns the error so it can be called directly; on the
        # wire an unresolvable target is a request error, not a success.
        if "error" in result:
            raise _RequestError(
                str(result["error"]), str(result.get("message", "unknown target"))
            )
        return result

    def _status(self) -> dict[str, Any]:
        enabled = self._robot_flag("isEnabled")
        disabled = self._robot_flag("isDisabled")
        autonomous = self._robot_flag("isAutonomous")
        teleop = self._robot_flag("isTeleop")
        test_mode = self._robot_flag("isTest")

        if autonomous:
            mode = "autonomous"
        elif teleop:
            mode = "teleop"
        elif test_mode:
            mode = "test"
        elif disabled:
            mode = "disabled"
        else:
            mode = None

        return {
            "agent_version": AGENT_VERSION,
            "python_version": platform.python_version(),
            "robot_class": type(self._robot).__name__,
            "robot_module": type(self._robot).__module__,
            "enabled": enabled,
            "disabled": disabled,
            "mode": mode,
            "loop_count": int(self._beat),
            "uptime_seconds": round(time.monotonic() - self._started_monotonic, 1),
            "last_loop_ms": self._last_loop_ms,
            "token_required": self._token is not None,
            "config": {
                "capture_stdout": self._capture_stdout,
                "swallow": self._swallow,
                "prefix": self._prefix,
            },
            "namespace_keys": sorted(
                key for key in self._namespace if not key.startswith("__")
            ),
        }

    def _robot_flag(self, name: str) -> bool | None:
        method = getattr(self._robot, name, None)
        if not callable(method):
            return None
        try:
            value = method()
        except Exception:
            return None
        return None if value is None else bool(value)

    def _run(self, code: str, mode: str = "auto", *, clear_logs: bool = False) -> dict:
        """Run ``code`` in the persistent namespace and capture its output.

        Reports all exceptions, including ``BaseException``, in the response
        instead of raising into the robot loop. ``clear_logs`` drains earlier
        log records before execution so this run's own output remains readable
        through ``logs``.
        """
        started = time.perf_counter()
        drained = self._logs(limit=-1, clear=True)["records"] if clear_logs else []
        stdout_buffer = io.StringIO()
        stderr_buffer = io.StringIO()
        result_repr: str | None = None
        exception: dict[str, Any] | None = None
        truncated = False

        source = code if isinstance(code, str) else str(code)
        self._register_source(source)

        try:
            compiled, kind = self._compile(source, mode)
        except SyntaxError as exc:
            exception, cut = self._exception_payload(exc)
            truncated = truncated or cut
        else:
            if self._capture_stdout:
                out_context = contextlib.redirect_stdout(stdout_buffer)
                err_context = contextlib.redirect_stderr(stderr_buffer)
            else:
                out_context = err_context = contextlib.nullcontext()
            try:
                with out_context, err_context:
                    if kind == "eval":
                        value = eval(compiled, self._namespace)  # noqa: S307
                    else:
                        exec(compiled, self._namespace)  # noqa: S102
                        value = None
            except BaseException as exc:  # noqa: BLE001 - report, never crash the loop
                exception, cut = self._exception_payload(exc)
                truncated = truncated or cut
            else:
                if kind == "eval":
                    try:
                        result_repr = repr(value)
                    except BaseException as exc:  # noqa: BLE001
                        exception, cut = self._exception_payload(exc)
                        truncated = truncated or cut

        result_repr, cut = _clip(result_repr)
        truncated = truncated or cut
        stdout_text, cut = _clip(stdout_buffer.getvalue())
        truncated = truncated or cut
        stderr_text, cut = _clip(stderr_buffer.getvalue())
        truncated = truncated or cut

        # ``logs`` reports robot print output; ``run`` is where it is captured.
        # The uncut buffers go in so the 2 KB record clip reports the real total.
        if stdout_text:
            self._append_log("stdout", stdout_buffer.getvalue())
        if stderr_text:
            self._append_log("stderr", stderr_buffer.getvalue())

        return {
            "result_repr": result_repr,
            "stdout": stdout_text,
            "stderr": stderr_text,
            "exception": exception,
            "duration_ms": _elapsed_ms(started),
            "truncated": truncated,
            "logs": drained,
        }

    def _compile(self, source: str, mode: str) -> tuple[Any, str]:
        """Compile ``source`` according to ``mode``; returns (code, kind)."""
        if mode == "eval":
            return compile(source, _RUN_FILENAME, "eval"), "eval"
        if mode == "exec":
            return compile(source, _RUN_FILENAME, "exec"), "exec"
        try:
            return compile(source, _RUN_FILENAME, "eval"), "eval"
        except SyntaxError:
            return compile(source, _RUN_FILENAME, "exec"), "exec"

    @staticmethod
    def _register_source(source: str, filename: str = _RUN_FILENAME) -> None:
        """Make tracebacks quote ``source`` at its own line numbers."""
        try:
            linecache.cache[filename] = (
                len(source),
                None,
                source.splitlines(True),
                filename,
            )
        except Exception:  # pragma: no cover - defensive
            pass

    def _exception_payload(self, exc: BaseException) -> tuple[dict[str, Any], bool]:
        message, message_cut = _clip(str(exc))
        traceback_text, traceback_cut = _clip(_format_exception(exc), TRACEBACK_LIMIT)
        return (
            {
                "type": type(exc).__name__,
                "message": message or "",
                "traceback": traceback_text or "",
            },
            message_cut or traceback_cut,
        )

    # -- runtime guard and log ring ---------------------------------------

    def _guard(self, fn: Callable[..., Any]) -> Callable[..., Any]:
        """Wrap ``fn`` so an exception from guarded robot code is recorded."""

        @functools.wraps(fn)
        def guarded(*args: Any, **kwargs: Any) -> Any:
            try:
                return fn(*args, **kwargs)
            except BaseException as exc:  # noqa: BLE001 - never crash the robot
                try:
                    self._record_error(exc)
                except BaseException:  # pragma: no cover - never mask the original
                    pass
                if not self._swallow:
                    raise
                return None

        # Lets a later agent find and replace this layer instead of stacking a
        # second one on the same (shared) robot class.
        setattr(guarded, GUARD_ATTRIBUTE, True)
        return guarded

    def _guard_loop_method(
        self, name: str, fn: Callable[..., Any]
    ) -> Callable[..., Any]:
        """Guard a loop callback; ``robotPeriodic`` also services on error.

        If ``robotPeriodic`` raises before its trailing ``periodic()`` call, the
        guard services once via ``_service_count`` so the debug channel stays
        alive without double-servicing.
        """
        if name != "robotPeriodic":
            return self._guard(fn)

        @functools.wraps(fn)
        def guarded(*args: Any, **kwargs: Any) -> Any:
            services_before = self._service_count
            try:
                return fn(*args, **kwargs)
            except BaseException as exc:  # noqa: BLE001 - never crash the robot
                try:
                    self._record_error(exc)
                except BaseException:  # pragma: no cover - never mask the original
                    pass
                if self._service_count == services_before:
                    # Its own guard: servicing must never mask the original
                    # exception or change the swallow/re-raise decision.
                    try:
                        self.periodic()
                    except BaseException:  # pragma: no cover
                        pass
                if not self._swallow:
                    raise
                return None

        setattr(guarded, GUARD_ATTRIBUTE, True)
        return guarded

    @staticmethod
    def _strip_guard(fn: Callable[..., Any]) -> Callable[..., Any]:
        """Return ``fn`` with any guard layers a previous agent installed removed."""
        while getattr(fn, GUARD_ATTRIBUTE, False):
            inner = getattr(fn, "__wrapped__", None)
            if inner is None:  # pragma: no cover - marker without a wrapper
                break
            fn = inner
        return fn

    @staticmethod
    def _loop_method(robot_class: type, name: str) -> types.FunctionType | None:
        """The plain function a robot class uses for loop callback ``name``."""
        for candidate in robot_class.__mro__:
            raw = candidate.__dict__.get(name, _MISSING)
            if raw is _MISSING:
                continue
            # Only ordinary methods: rebinding a static/classmethod as a plain
            # function would change how it binds.
            return raw if isinstance(raw, types.FunctionType) else None
        return None

    def _install_loop_guards(self) -> list[str]:
        """Guard the robot's loop callbacks in place; return the names wrapped.

        Idempotent: a previously installed guard is unwrapped first, so a class
        shared by several agents ends up with exactly one guard layer no matter
        how many agents are constructed over it.
        """
        if not self._enabled:
            return []
        robot_class = type(self._robot)
        wrapped: list[str] = []
        for name in LOOP_METHOD_NAMES:
            method = self._loop_method(robot_class, name)
            if method is None:
                continue
            guard = self._guard_loop_method(name, self._strip_guard(method))
            try:
                setattr(robot_class, name, guard)
            except (AttributeError, TypeError):  # pragma: no cover - exotic class
                continue
            wrapped.append(name)
        return wrapped

    def _record_error(self, exc: BaseException) -> None:
        """Record ``exc`` in the log ring, coalescing identical full tracebacks.

        Hashes the unclipped traceback so identical errors at different call
        sites stay separate while repeated failures at one line increment count.
        """
        try:
            full_text = _format_exception(exc)
        except Exception:  # pragma: no cover - defensive
            full_text = f"{type(exc).__name__}: {exc}"
        digest = hashlib.sha256(
            full_text.encode("utf-8", "backslashreplace")
        ).hexdigest()
        key = (type(exc).__name__, digest)
        text, _ = _clip(full_text, LOG_TEXT_LIMIT)
        text = text or ""
        existing = self._log_index.get(key)
        if existing is not None:
            existing["count"] += 1
            return
        self._append_log("error", text, key)

    def _append_log(
        self,
        kind: str,
        text: str,
        key: tuple[str, str] | None = None,
    ) -> dict[str, Any]:
        """Append one record, dropping the oldest when the ring is full."""
        # Every record is bounded by LOG_TEXT_LIMIT, whatever its producer sent.
        text = _clip(text, LOG_TEXT_LIMIT)[0] or ""
        record = {"seq": self._log_next_seq, "kind": kind, "text": text, "count": 1}
        self._log_next_seq += 1
        if len(self._log_ring) == self._log_ring.maxlen:
            evicted_key = self._log_keys.popleft()
            if evicted_key is not None:
                self._log_index.pop(evicted_key, None)
            self._log_ring.popleft()
        self._log_ring.append(record)
        self._log_keys.append(key)
        if key is not None:
            self._log_index[key] = record
        return record

    def _logs(
        self,
        limit: int = 50,
        since: int | None = None,
        clear: bool = False,
    ) -> dict[str, Any]:
        """Recent log records, newest ``limit`` of those after ``since``.

        ``next_seq`` is a cursor: the newest seq issued so far, whether or not
        that record is in the returned window. Pass it as ``since`` next time to
        see only what is new. It is not reset by ``clear``, so a drained ring
        cannot hand the same seq out twice.
        """
        records = list(self._log_ring)
        if since is not None:
            records = [record for record in records if record["seq"] > since]
        if limit >= 0:
            records = records[-limit:] if limit else []
        snapshot = [dict(record) for record in records]
        if clear:
            self._log_ring.clear()
            self._log_keys.clear()
            self._log_index.clear()
        return {"records": snapshot, "next_seq": self._log_next_seq - 1}

    def _inspect(self, target: str, members: bool = False) -> dict[str, Any]:
        """Describe the namespace object at the dotted ``target``.

        Returns ``{"error": "unknown_target", ...}`` instead of raising, so the
        robot-side caller can decide how to report it.
        """
        response: dict[str, Any] = {
            "target": target,
            "repr": None,
            "type": None,
            "signature": None,
            "doc": None,
            "members": [],
        }

        parts = str(target).split(".")
        head, rest = parts[0], parts[1:]
        if not head or head not in self._namespace:
            return {
                **response,
                "error": "unknown_target",
                "message": f"{head!r} is not in the namespace",
            }
        obj = self._namespace[head]
        for part in rest:
            try:
                obj = getattr(obj, part)
            except Exception as exc:  # noqa: BLE001 - any failure means unresolved
                return {
                    **response,
                    "error": "unknown_target",
                    "message": (
                        f"cannot resolve {target!r}: "
                        f"{type(exc).__name__}: {exc}"
                    ),
                }

        try:
            printed = repr(obj)
        except Exception as exc:  # noqa: BLE001 - never crash on a bad repr
            printed = f"<unrepresentable {type(exc).__name__}: {exc}>"
        response["repr"] = _clip(printed, OUTPUT_LIMIT)[0]
        obj_type = type(obj)
        response["type"] = f"{obj_type.__module__}.{obj_type.__qualname__}"

        if callable(obj):
            try:
                response["signature"] = str(inspect.signature(obj))
            except (TypeError, ValueError):
                response["signature"] = None
            try:
                doc = inspect.getdoc(obj)
            except Exception:  # noqa: BLE001 - never crash on a bad docstring
                doc = None
            response["doc"] = _clip(doc, OUTPUT_LIMIT)[0]
        if members:
            response["members"] = sorted(
                name for name in dir(obj) if not name.startswith("__")
            )
        return response
