package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import static edu.wpi.first.math.geometry.Rotation2d.fromRotations;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.lib.generic.GenericSubsystem;
import frc.lib.generic.hardware.encoder.Encoder;
import frc.lib.generic.hardware.motor.Motor;
import frc.lib.generic.hardware.motor.MotorProperties;

public class SwerveModule extends GenericSubsystem {

    public SwerveModuleState targetState = new SwerveModuleState();
    public Motor driveMotor, steerMotor;
    public Encoder swerveEncoder;

    public SwerveModule(Motor driveMotor, Motor steerMotor, Encoder swerveEncoder) {
        this.driveMotor = driveMotor;
        this.steerMotor = steerMotor;
        this.swerveEncoder = swerveEncoder;
    }

    public SwerveModuleState getTargetState() {
        return targetState;
    }

    public void setTargetState(Rotation2d angle, double Mps) {
        targetState = new SwerveModuleState(Mps, angle);
        targetState.optimize(getCurrentAngle());

        double targetRps = targetState.speedMetersPerSecond / (Math.PI * SwerveModuleConstants.WHEEL_DIAMETER);

        driveMotor.setOutput(MotorProperties.ControlMode.VELOCITY, targetRps);
        steerMotor.setOutput(MotorProperties.ControlMode.POSITION, targetState.angle.getRotations());
    }

    protected void setTargetAngle(Rotation2d angle) {
        steerMotor.setOutput(MotorProperties.ControlMode.POSITION, angle.getRotations());
    }

    public double getCurrent(){
        return driveMotor.getCurrent();
    }

    protected void stop() {
        driveMotor.stopMotor();
        steerMotor.stopMotor();
    }

    public double getMotorVelocity(){
        return steerMotor.getMotorVelocity();
    }

    public double rpsToRds() {
        return driveMotor.getMotorVelocity() * 2 * Math.PI;
    }

    public Rotation2d getCurrentAngle() {
            return Rotation2d.fromRotations(swerveEncoder.getEncoderPosition());
//        return fromRotations(steerMotor.getSystemPosition());
    }

}