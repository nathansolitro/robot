from wpilib import XboxController
from magicbot import MagicRobot

from components.drivetrain.drivetrain import Drivetrain
from components.drivetrain.io.base_io import DrivetrainIOBase
from components.drivetrain.io.real_io import RealDrivetrainIO
from components.drivetrain.io.sim_io import SimDrivetrainIO

from components.intake.intake import Intake
from components.intake.io import RealIntakeIO, SimIntakeIO, IntakeIOBase


class Robot(MagicRobot):
    drivetrain: Drivetrain
    drivetrain_io: DrivetrainIOBase
    intake_io: IntakeIOBase
    intake: Intake

    controller: XboxController

    def createObjects(self):
        self.controller = XboxController(0)

        if self.isSimulation():
            self.drivetrain_io = SimDrivetrainIO()
            self.intake_io = SimIntakeIO()
        else:
            self.drivetrain_io = RealDrivetrainIO()
            self.intake_io = RealIntakeIO()

    def teleopPeriodic(self):
        self.drivetrain.drive(
            self.controller.getLeftY(),
            self.controller.getRightX()
        )
        if self.controller.getBButton() and not self.controller.getAButton():
            self.intake.set_percent(-1.0)
        elif self.controller.getAButton() and not self.controller.getBButton():
            self.intake.set_percent(1.0)
        