package frc.robot.subsystems.swerve;

import frc.lib.generic.hardware.encoder.Encoder;
import frc.lib.generic.hardware.encoder.EncoderFactory;
import frc.lib.generic.hardware.motor.Motor;
import frc.lib.generic.hardware.motor.MotorFactory;

import static frc.robot.utilities.PortsConstants.SwervePorts.*;
import static frc.robot.utilities.PortsConstants.SwervePorts.RR_STEER_MOTOR_PORT;

public class SwerveModuleConstants {
    protected final Motor SWERVE_ANGLE_MOTOR_RL = MotorFactory.createTalonFX("SWERVE_ANGLE_MOTOR_TOP", RL_STEER_MOTOR_PORT),
            SWERVE_ANGLE_MOTOR_FL = MotorFactory.createTalonFX("SWERVE_ANGLE_MOTOR_LEFT", FL_STEER_MOTOR_PORT),
            SWERVE_ANGLE_MOTOR_FR = MotorFactory.createTalonFX("SWERVE_ANGLE_MOTOR_RIGHT", FR_STEER_MOTOR_PORT),
            SWERVE_ANGLE_MOTOR_RR = MotorFactory.createTalonFX("SWERVE_ANGLE_MOTOR_BOTTOM", RR_STEER_MOTOR_PORT);

    protected final Encoder SWERVE_ENCODER_FL = EncoderFactory.createCanCoder("SWERVE_ENCODER_FL", FL_STEER_ENCODER_PORT),
        SWERVE_ENCODER_FR = EncoderFactory.createCanCoder("SWERVE_ENCODER_FR", FR_STEER_ENCODER_PORT),
        SWERVE_ENCODER_RL = EncoderFactory.createCanCoder("SWERVE_ENCODER_RL", RL_STEER_ENCODER_PORT),
        SWERVE_ENCODER_RR = EncoderFactory.createCanCoder("SWERVE_ENCODER_RR", RR_STEER_ENCODER_PORT);

    protected final Motor SWERVE_DRIVE_MOTOR_FL = MotorFactory.createTalonFX("SWERVE_DRIVE_MOTOR_FL", FL_DRIVE_MOTOR_PORT),
        SWERVE_DRIVE_MOTOR_FR = MotorFactory.createTalonFX("SWERVE_DRIVE_MOTOR_FR", FR_DRIVE_MOTOR_PORT),
        SWERVE_DRIVE_MOTOR_RL = MotorFactory.createTalonFX("SWERVE_DRIVE_MOTOR_RL", RL_DRIVE_MOTOR_PORT),
        SWERVE_DRIVE_MOTOR_RR = MotorFactory.createTalonFX("SWERVE_DRIVE_MOTOR_RR", RR_DRIVE_MOTOR_PORT);
}
