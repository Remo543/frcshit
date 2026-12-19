package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.generic.GenericSubsystem;

public class Swerve extends GenericSubsystem {
    protected static final SwerveModule FL_MODULE = new SwerveModule(SwerveModuleConstants.FL_DRIVE_MOTOR, SwerveModuleConstants.FL_STEER_MOTOR, SwerveModuleConstants.FL_STEER_ENCODER);
    protected static final SwerveModule FR_MODULE = new SwerveModule(SwerveModuleConstants.FR_DRIVE_MOTOR, SwerveModuleConstants.FR_STEER_MOTOR, SwerveModuleConstants.FR_STEER_ENCODER);
    protected static final SwerveModule RL_MODULE = new SwerveModule(SwerveModuleConstants.RL_DRIVE_MOTOR, SwerveModuleConstants.RL_STEER_MOTOR, SwerveModuleConstants.RL_STEER_ENCODER);
    protected static final SwerveModule RR_MODULE = new SwerveModule(SwerveModuleConstants.RR_DRIVE_MOTOR, SwerveModuleConstants.RR_STEER_MOTOR, SwerveModuleConstants.RR_STEER_ENCODER);

    protected static final SwerveDriveKinematics SWERVE_KINEMATICS = new SwerveDriveKinematics(
            SwerveConstants.FL_MODULE_POSITION,
            SwerveConstants.FR_MODULE_POSITION,
            SwerveConstants.RL_MODULE_POSITION,
            SwerveConstants.RR_MODULE_POSITION
    );

    protected static final SwerveDriveOdometry SwerveOdometry = new SwerveDriveOdometry(
            SWERVE_KINEMATICS,
            Rotation2d.fromRotations(SwerveConstants.GYRO.getYawRotations()),
            getModulePositions()
    );

    private static SwerveModulePosition getModulePosition(SwerveModule module) {
        double distanceMeters = module.driveMotor.getSystemPosition() * Math.PI * SwerveModuleConstants.WHEEL_DIAMETER;
        return new SwerveModulePosition(distanceMeters, module.getCurrentAngle());
    }

    private static SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
                getModulePosition(FL_MODULE),
                getModulePosition(FR_MODULE),
                getModulePosition(RL_MODULE),
                getModulePosition(RR_MODULE)
        };
    }

    @Override
    public void periodic() {
        SwerveOdometry.update(
                Rotation2d.fromRotations(SwerveConstants.GYRO.getYawRotations()),
                getModulePositions()
        );
    }

    public Pose2d getPose() {
        return SwerveOdometry.getPoseMeters();
    }

    public SwerveModuleState[] SwerveModuleStates(ChassisSpeeds chassisSpeeds) {
        return SWERVE_KINEMATICS.toSwerveModuleStates(chassisSpeeds);
    }

    public void drive(ChassisSpeeds chassisSpeeds) {
        SwerveModuleState[] states = SwerveModuleStates(chassisSpeeds);
        FL_MODULE.setTargetState(states[0].angle, states[0].speedMetersPerSecond);
        FR_MODULE.setTargetState(states[1].angle, states[1].speedMetersPerSecond);
        RL_MODULE.setTargetState(states[2].angle, states[2].speedMetersPerSecond);
        RR_MODULE.setTargetState(states[3].angle, states[3].speedMetersPerSecond);
    }

    public Command stopSwerve() {
        return Commands.runOnce(() -> {
            FL_MODULE.driveMotor.stopMotor();
            FR_MODULE.driveMotor.stopMotor();
            RL_MODULE.driveMotor.stopMotor();
            RR_MODULE.driveMotor.stopMotor();
            FL_MODULE.steerMotor.stopMotor();
            FR_MODULE.steerMotor.stopMotor();
            RL_MODULE.steerMotor.stopMotor();
            RR_MODULE.steerMotor.stopMotor();
        }, this);
    }
}