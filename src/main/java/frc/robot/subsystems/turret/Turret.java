package frc.robot.subsystems.turret;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.lib.generic.GenericSubsystem;
import frc.lib.generic.hardware.motor.MotorProperties;
import org.littletonrobotics.junction.Logger;

import static frc.robot.RobotContainer.POSE_ESTIMATOR;
import static frc.robot.subsystems.turret.TurretConstants.*;
import static frc.robot.utilities.FieldConstants.hubPos;

public class Turret extends GenericSubsystem {
    public Command setTargetPosition(Rotation2d targetAngle) {
        return Commands.run(() -> {
            TURRET_MOTOR.setOutput(MotorProperties.ControlMode.POSITION, targetAngle.getRotations());
        },this);
    }

    public Command stopMotor() {
        return Commands.runOnce(TURRET_MOTOR::stopMotor);
    }

    public Command minMaxArm() {
        return new SequentialCommandGroup(setTargetPosition(MAX_ANGLE), setTargetPosition(MIN_ANGLE));
    }

    public Command autoAimHub() {
        return Commands.run(() -> {
            final Pose2d robotPos2d = POSE_ESTIMATOR.getPose();
            final double dx = hubPos.getX() - robotPos2d.getX();
            final double dy = hubPos.getY() - robotPos2d.getY();

            final Rotation2d fieldAngle = Rotation2d.fromRadians(Math.atan2(dy, dx));
            final Rotation2d turretAngle = fieldAngle.minus(robotPos2d.getRotation());

            TURRET_MOTOR.setOutput(MotorProperties.ControlMode.POSITION, turretAngle.getRotations());
        }, this);
    }

    @Override
    public void periodic() {
        if (TURRET_MECHANISM != null) {
            final Pose3d current3dPose = new Pose3d(
                    new Translation3d(0, 0, 0.5),
                    new Rotation3d(
                            0,
                            0,
                            getCurrentPosition().getRadians())
            );
            Logger.recordOutput("Components/TurretPose", current3dPose);

            TURRET_MECHANISM.updateCurrentAngle(getCurrentPosition());
            TURRET_MECHANISM.updateTargetAngle(getTargetPosition());
            Logger.recordOutput("HUB/HubPose", hubPos);
        }
    }

    public Rotation2d getCurrentPosition() {
        return Rotation2d.fromRotations(TURRET_MOTOR.getSystemPosition());
    }

    public Rotation2d getTargetPosition() {
        return Rotation2d.fromRotations(TURRET_MOTOR.getClosedLoopTarget());
    }

}
//