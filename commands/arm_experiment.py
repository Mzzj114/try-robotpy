"""Local, hold-to-run controls for the dedicated arm simulator."""

from collections.abc import Callable

import commands2

from subsystems.arm import Arm
from subsystems.arm_experiment import Move


class MoveArmExperiment(commands2.Command):
    def __init__(self, arm: Arm, move: Move, held: Callable[[], bool]) -> None:
        super().__init__()
        self.addRequirements(arm)
        self.arm, self.move, self.held = arm, move, held
        self.accepted = False

    def initialize(self) -> None:
        self.accepted = self.arm._pressExperiment(self.move, self.held)

    def isFinished(self) -> bool:
        return not self.accepted or not self.held()

    def end(self, interrupted: bool) -> None:
        if self.accepted:
            self.arm.releaseMove()
        self.accepted = False
