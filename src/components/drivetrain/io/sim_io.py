from components.drivetrain.io.base_io import DrivetrainIOBase

from wpilib.simulation import DifferentialDrivetrainSim

from wpimath.geometry import Pose2d
from wpimath.system.plant import DCMotor

from components.drivetrain.constants import DrivetrainConstants as const

DC_MOTOR = DCMotor.CIM(1)

class SimDrivetrainIO(DrivetrainIOBase):
    def __init__(self) -> None:
        self._diff_drive = DifferentialDrivetrainSim(
            driveMotor=DC_MOTOR, 
            gearing=const.GEAR_RATIO,
            trackWidth=const.TRACK_WIDTH, 
            J=const.MOI, 
            mass=const.MASS,
            wheelRadius=const.WHEEL_RADIUS
        )
        self._left_voltage = 0
        self._right_voltage = 0

    def get_pose(self) -> Pose2d | None:
        return self._diff_drive.getPose()

    def set_left_voltage(self, voltage: float) -> None:
        self._left_voltage = voltage

    def set_right_voltage(self, voltage: float) -> None:
        self._right_voltage = voltage

    def update(self) -> None:
        self._diff_drive.setInputs(
            self._left_voltage,
            self._right_voltage
        )
        self._diff_drive.update(const.CLOCK_SPEED)
