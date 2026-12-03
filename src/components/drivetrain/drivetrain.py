from magicbot import will_reset_to
from magicbot.magiccomponent import MagicComponent
from wpilib import Field2d, RobotController, SmartDashboard
from wpimath.kinematics import DifferentialDriveKinematics, ChassisSpeeds

from lemonlib.smart.profile import SmartProfile

from components.drivetrain.io.base_io import DrivetrainIOBase

from components.drivetrain.constants import DrivetrainConstants as const


class Drivetrain(MagicComponent):
    drivetrain_io: DrivetrainIOBase

    left_controller = SmartProfile(
        "Left Controller",
        {
            "kP": 1.0,
            "kI": 0.0,
            "kD": 1.0,
        },
        tuning_enabled=True,
    )
    right_controller = SmartProfile(
        "Right Controller",
        {
            "kP": 1.0,
            "kI": 0.0,
            "kD": 1.0,
        },
        tuning_enabled=True,
    )
    forward_percent = will_reset_to(0.0)
    angular_percent = will_reset_to(0.0)

    def setup(self) -> None:
        self._field = Field2d()
        self._kinematics = DifferentialDriveKinematics(const.TRACK_WIDTH)
        SmartDashboard.putData("Field", self._field)

    def drive(self, forward_percent: float, angular_percent: float) -> None:
        self.forward_percent = forward_percent
        self.angular_percent = angular_percent

    def on_enable(self) -> None:
        self.left_pid = self.left_controller.create_wpi_pid_controller()
        self.right_pid = self.right_controller.create_wpi_pid_controller()

    def execute(self) -> None:
        chassis = ChassisSpeeds(
            self.forward_percent * const.MAX_FORWARD_VELOCITY,
            0.0, 
            self.angular_percent * const.MAX_TURN_VELOCITY
        )
        velocities = self._kinematics.toWheelSpeeds(chassis)

        left_voltage = self.left_pid.calculate(velocities.left / const.MAX_FORWARD_VELOCITY * RobotController.getBatteryVoltage())
        self.left_pid.setSetpoint(velocities.left)

        right_voltage = self.right_pid.calculate(velocities.right / const.MAX_FORWARD_VELOCITY * RobotController.getBatteryVoltage())
        self.right_pid.setSetpoint(velocities.right)

        self.drivetrain_io.set_left_voltage(left_voltage)
        self.drivetrain_io.set_right_voltage(right_voltage)
        self.drivetrain_io.update()

        pose = self.drivetrain_io.get_pose()
        if pose is not None:
            self._field.setRobotPose(pose)
            SmartDashboard.putData("Field", self._field)
            SmartDashboard.putNumber("X", round(pose.x, 2))
            SmartDashboard.putNumber("Y", round(pose.y, 2))
            SmartDashboard.putNumber("Rot", round(pose.rotation().degrees(), 2))
