"""Basic pyfrc tests for the minimal RobotPy project."""

from pathplannerlib.auto import NamedCommands
from pyfrc.test_support.controller import TestController


def test_robot_init(control: TestController) -> None:
    """Verify the robot can be initialized without raising exceptions."""
    with control.run_robot():
        # robotInit has been called at this point
        assert control.robot_is_alive


def test_named_commands_are_registered(control: TestController) -> None:
    """Every name used by the autos must resolve before the auto is loaded.

    PathPlanner only warns about a missing name, so an unregistered command
    makes an auto silently skip that step. This is the regression test.
    """
    expected = ("ExtendArm", "RetractArm", "Grab", "Release", "Align")

    with control.run_robot():
        missing = [name for name in expected if not NamedCommands.hasCommand(name)]
        assert missing == [], f"unregistered named commands: {missing}"


def test_disabled_mode(control: TestController) -> None:
    """Verify the robot enters disabled mode without crashing."""
    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=False, enabled=False)
        assert control.robot_is_alive


def test_autonomous_mode(control: TestController) -> None:
    """Verify the robot enters autonomous mode without crashing."""
    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=True, enabled=True)
        assert control.robot_is_alive
