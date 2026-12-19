package frc.robot.subsystems.swerve;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.utilities.PortsConstants;

public class swerve {
    protected static final SwerveModule FL_MODULE = new SwerveModule(SwerveModuleConstants.FL_DRIVE_MOTOR, SwerveModuleConstants.FL_STEER_MOTOR, SwerveModuleConstants.FL_STEER_ENCODER);
    protected static final SwerveModule FR_MODULE = new SwerveModule(SwerveModuleConstants.FR_DRIVE_MOTOR, SwerveModuleConstants.FR_STEER_MOTOR, SwerveModuleConstants.FR_STEER_ENCODER);
    protected static final SwerveModule RL_MODULE = new SwerveModule(SwerveModuleConstants.RL_DRIVE_MOTOR, SwerveModuleConstants.RL_STEER_MOTOR, SwerveModuleConstants.RL_STEER_ENCODER);
    protected static final SwerveModule RR_MODULE = new SwerveModule(SwerveModuleConstants.RR_DRIVE_MOTOR, SwerveModuleConstants.RR_STEER_MOTOR, SwerveModuleConstants.RR_STEER_ENCODER);

    protected static final SwerveDriveOdometry SwerveOdometry = new SwerveDriveOdometry(
            new SwerveDriveKinematics(
                    SwerveConstants.FL_MODULE_POSITION,
                    SwerveConstants.FR_MODULE_POSITION,
                    SwerveConstants.RL_MODULE_POSITION,
                    SwerveConstants.RR_MODULE_POSITION
            ),
            PortsConstants.SwerveConstants.SwerveGyro.getRotation2d()
    );

    public SwerveModuleState[] SwerveModuleStates(ChassisSpeeds chassisSpeeds) {
        SwerveDriveKinematics chassisSpeedsToModuleStates = new SwerveDriveKinematics(
                SwerveConstants.FL_MODULE_POSITION,
                SwerveConstants.FR_MODULE_POSITION,
                SwerveConstants.RL_MODULE_POSITION,
                SwerveConstants.RR_MODULE_POSITION
        );
        return chassisSpeedsToModuleStates.toSwerveModuleStates(chassisSpeeds);
    }

    public Command stopSwerve() {
        return Commands.runOnce(() ->
                {FL_MODULE.driveMotor.stopMotor();
                    FR_MODULE.driveMotor.stopMotor();
                    RL_MODULE.driveMotor.stopMotor();
                    RR_MODULE.driveMotor.stopMotor();}
        );
    }
}