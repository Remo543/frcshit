package frc.robot.subsystems.arm;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.lib.generic.GenericSubsystem;
import frc.lib.generic.hardware.motor.MotorProperties;
import org.littletonrobotics.junction.Logger;

import static frc.robot.RobotContainer.POSE_ESTIMATOR;
import static frc.robot.subsystems.arm.ArmConstants.*;
import static frc.robot.utilities.FieldConstants.hubPos;

public class Arm extends GenericSubsystem {
    public Command setTargetPosition(Rotation2d targetAngle) {
        return Commands.run(() -> {
            ARM_MOTOR.setOutput(MotorProperties.ControlMode.POSITION, targetAngle.getRotations());
        },this);
    }

    public Command stopMotor() {
        return Commands.runOnce(ARM_MOTOR::stopMotor);
    }

    ;

    public Command minMaxArm() {
        return new SequentialCommandGroup(setTargetPosition(MAX_ANGLE), setTargetPosition(MIN_ANGLE));
    }

    public Command autoAimHub() {
        return Commands.run(() -> {
            final Pose2d robotPos2d = POSE_ESTIMATOR.getPose();
            final double dx = hubPos.getX() - robotPos2d.getX();
            final double dz = hubPos.getZ();

            final Rotation2d angle = Rotation2d.fromRadians(Math.atan2(dz, dx));
            ARM_MOTOR.setOutput(MotorProperties.ControlMode.POSITION, angle.getRotations());
        });
    }

    @Override
    public void periodic() {
        if (ARM_MECHANISM != null) {
            final Pose3d current3dPose = new Pose3d(
                    new Translation3d(0, 0, 0.5),
                    new Rotation3d(
                            0,
                            getCurrentPosition().getRadians(),
                            0
                    )
            );
            Logger.recordOutput("Components/OmerPose", current3dPose);

            ARM_MECHANISM.updateCurrentAngle(getCurrentPosition());
            ARM_MECHANISM.updateTargetAngle(getTargetPosition());
            Logger.recordOutput("HUB/HubPose", hubPos);
        }
    }

    public Rotation2d getCurrentPosition() {
        return Rotation2d.fromRotations(ARM_MOTOR.getSystemPosition());
    }

    public Rotation2d getTargetPosition() {
        return Rotation2d.fromRotations(ARM_MOTOR.getClosedLoopTarget());
    }
}