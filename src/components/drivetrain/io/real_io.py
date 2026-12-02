from components.drivetrain.io.base_io import DrivetrainIOBase

from phoenix6.hardware import TalonFX
from phoenix6.canbus import CANBus
from phoenix6.controls import Follower
from phoenix6.signals import MotorAlignmentValue

from wpimath import Pose2d, DCMotor

DC_MOTOR = DCMotor.cim(1)

class RealDrivetrainIO(DrivetrainIOBase):
    def __init__(self) -> None:
        self._front_left_drive = TalonFX(11, CANBus(""))
        self._back_left_drive = TalonFX(12, CANBus(""))
        self._front_right_drive = TalonFX(13, CANBus(""))
        self._back_right_drive = TalonFX(14, CANBus(""))

        self._back_left_drive.set_control(
            Follower(11, MotorAlignmentValue.ALIGNED)
        )

        self._back_right_drive.set_control(
            Follower(13, MotorAlignmentValue.ALIGNED)
        )

    def get_pose(self) -> Pose2d | None:
        return None

    def set_left_voltage(self, voltage: float) -> None:
        self._front_left_drive.setVoltage(voltage)

    def set_right_voltage(self, voltage: float) -> None:
        self._front_right_drive.setVoltage(voltage)
