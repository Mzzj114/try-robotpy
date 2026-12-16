"""Basic pyfrc smoke tests and deployed-auto interface checks."""

import json
from pathlib import Path
from typing import Any

import commands.arm_auto as arm_auto_module
import pytest
from pathplannerlib.auto import NamedCommands
from pyfrc.test_support.controller import TestController

_AUTO_DIR = (
    Path(__file__).resolve().parents[1] / "deploy" / "pathplanner" / "autos"
)


def _named_commands(node: Any) -> set[str]:
    """Return every named-command reference in an auto command tree."""
    names: set[str] = set()
    if isinstance(node, dict):
        if node.get("type") == "named":
            names.add(node["data"]["name"])
        for value in node.values():
            names.update(_named_commands(value))
    elif isinstance(node, list):
        for value in node:
            names.update(_named_commands(value))
    return names


def test_robot_init(control: TestController) -> None:
    """Verify the robot can be initialized without raising exceptions."""
    with control.run_robot():
        assert control.robot_is_alive


def _deployed_named_commands() -> set[str]:
    required: set[str] = set()
    for auto_file in _AUTO_DIR.glob("*.auto"):
        auto_data = json.loads(auto_file.read_text(encoding="utf-8"))
        required.update(_named_commands(auto_data["command"]))
    assert required, "no named commands found in deployed autos"
    return required


def test_named_commands_are_registered(control: TestController) -> None:
    """Every name used by a deployed auto must resolve after robotInit."""
    required = _deployed_named_commands()

    with control.run_robot():
        missing = sorted(
            name for name in required if not NamedCommands.hasCommand(name)
        )
        assert missing == [], f"unregistered named commands: {missing}"


def test_auto_is_constructed_after_named_commands_are_registered(
    control: TestController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """PathPlanner parses the auto in its constructor, so registration precedes it."""
    required = _deployed_named_commands()
    missing_at_parse: list[str] | None = None

    class RecordingPathPlannerAuto:
        def __init__(self, name: str) -> None:
            nonlocal missing_at_parse
            missing_at_parse = sorted(
                command for command in required if not NamedCommands.hasCommand(command)
            )
            self.name = name

    monkeypatch.setattr(
        arm_auto_module, "PathPlannerAuto", RecordingPathPlannerAuto
    )

    with control.run_robot():
        assert missing_at_parse == []


def test_disabled_mode(control: TestController) -> None:
    """Verify the robot enters disabled mode without crashing."""
    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=False, enabled=False)
        assert control.robot_is_alive


def test_teleop_mode(control: TestController) -> None:
    """Verify enabling teleop runs the periodic control loops without crashing."""
    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=False, enabled=True)
        assert control.robot_is_alive


def test_autonomous_mode(control: TestController) -> None:
    """Verify the robot enters autonomous mode without crashing."""
    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=True, enabled=True)
        assert control.robot_is_alive
