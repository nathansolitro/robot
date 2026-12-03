from components.drivetrain.io.base_io import DrivetrainIOBase

from wpilib import RobotController

from phoenix5 import TalonSRX, TalonSRXControlMode

from wpimath.geometry import Pose2d
from wpimath.system.plant import DCMotor

DC_MOTOR = DCMotor.CIM(1)

class RealDrivetrainIO(DrivetrainIOBase):
    def __init__(self) -> None:
        self._front_left = TalonSRX(11)
        self._back_left = TalonSRX(12)
        self._front_right = TalonSRX(13)
        self._back_right = TalonSRX(14)


    def get_pose(self) -> Pose2d | None:
        return None

    def set_left_voltage(self, voltage: float) -> None:
        self._front_left.set(TalonSRXControlMode.PercentOutput, voltage / RobotController.getBatteryVoltage())
        self._back_left.set(TalonSRXControlMode.PercentOutput, voltage / RobotController.getBatteryVoltage())

    def set_right_voltage(self, voltage: float) -> None:
        self._front_right.set(TalonSRXControlMode.PercentOutput, voltage / RobotController.getBatteryVoltage())
        self._back_right.set(TalonSRXControlMode.PercentOutput, voltage / RobotController.getBatteryVoltage())
