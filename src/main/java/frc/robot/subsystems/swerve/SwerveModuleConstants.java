package frc.robot.subsystems.swerve;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.generic.hardware.encoder.*;
import frc.lib.generic.hardware.motor.*;
import frc.lib.generic.simulation.SimProperties;

import static frc.robot.utilities.PortsConstants.SwervePorts.*;

public class SwerveModuleConstants {
    public static final double WHEEL_DIAMETER = 0.1016;
    public static final double DRIVE_GEAR_RATIO = 6.75;
    public static final double STEER_GEAR_RATIO = 12.8;
    public static final double DRIVE_STATOR_CURRENT_LIMIT = 80.0;

    protected static final Motor
            FL_DRIVE_MOTOR = MotorFactory.createTalonFX("FL_DRIVE_MOTOR", FL_DRIVE_MOTOR_PORT),
            FR_DRIVE_MOTOR = MotorFactory.createTalonFX("FR_DRIVE_MOTOR", FR_DRIVE_MOTOR_PORT),
            RL_DRIVE_MOTOR = MotorFactory.createTalonFX("RL_DRIVE_MOTOR", RL_DRIVE_MOTOR_PORT),
            RR_DRIVE_MOTOR = MotorFactory.createTalonFX("RR_DRIVE_MOTOR", RR_DRIVE_MOTOR_PORT);

    protected static final Motor
            FL_STEER_MOTOR = MotorFactory.createTalonFX("FL_STEER_MOTOR", FL_STEER_MOTOR_PORT),
            FR_STEER_MOTOR = MotorFactory.createTalonFX("FR_STEER_MOTOR", FR_STEER_MOTOR_PORT),
            RL_STEER_MOTOR = MotorFactory.createTalonFX("RL_STEER_MOTOR", RL_STEER_MOTOR_PORT),
            RR_STEER_MOTOR = MotorFactory.createTalonFX("RR_STEER_MOTOR", RR_STEER_MOTOR_PORT);

    protected static final Encoder
            FL_STEER_ENCODER = EncoderFactory.createCanCoder("FL_STEER_ENCODER", FL_STEER_ENCODER_PORT),
            FR_STEER_ENCODER = EncoderFactory.createCanCoder("FR_STEER_ENCODER", FR_STEER_ENCODER_PORT),
            RL_STEER_ENCODER = EncoderFactory.createCanCoder("RL_STEER_ENCODER", RL_STEER_ENCODER_PORT),
            RR_STEER_ENCODER = EncoderFactory.createCanCoder("RR_STEER_ENCODER", RR_STEER_ENCODER_PORT);

    protected static final Motor[] SWERVE_DRIVE_MOTORS = {FL_DRIVE_MOTOR, FR_DRIVE_MOTOR, RL_DRIVE_MOTOR, RR_DRIVE_MOTOR};
    protected static final Motor[] SWERVE_STEER_MOTORS = {FL_STEER_MOTOR, FR_STEER_MOTOR, RL_STEER_MOTOR, RR_STEER_MOTOR};
    protected static final Encoder[] SWERVE_STEER_ENCODERS = {FL_STEER_ENCODER, FR_STEER_ENCODER, RL_STEER_ENCODER, RR_STEER_ENCODER};

    private static final double[] ENCODER_OFFSETS = {0.0, 0.0, 0.0, 0.0};

    static {
        for (int i = 0; i < 4; i++) {
            configureEncoder(SWERVE_STEER_ENCODERS[i], SWERVE_STEER_MOTORS[i], ENCODER_OFFSETS[i]);
            configureDriveMotor(SWERVE_DRIVE_MOTORS[i]);
            configureSteerMotor(SWERVE_STEER_MOTORS[i], SWERVE_STEER_ENCODERS[i]);
        }
    }

    private static void configureDriveMotor(Motor motor) {
        final MotorConfiguration config = new MotorConfiguration();
        config.idleMode = MotorProperties.IdleMode.BRAKE;
        config.gearRatio = DRIVE_GEAR_RATIO;
        config.statorCurrentLimit = DRIVE_STATOR_CURRENT_LIMIT;
        config.slot = new MotorProperties.Slot(1, 0, 0);
        config.simulationSlot = new MotorProperties.Slot(1, 0, 0, 0, 0, 0);
        config.simulationProperties = new SimProperties.Slot(
                SimProperties.SimulationType.SIMPLE_MOTOR,
                DCMotor.getKrakenX60(1),
                DRIVE_GEAR_RATIO,
                0.001
        );

        motor.configure(config);
        motor.setupSignalUpdates(MotorSignal.POSITION_AND_VELOCITY);
        motor.setupSignalUpdates(MotorSignal.CURRENT);
        motor.setupSignalUpdates(MotorSignal.VOLTAGE);
    }

    private static void configureSteerMotor(Motor motor, Encoder encoder) {
        final MotorConfiguration config = new MotorConfiguration();
        config.idleMode = MotorProperties.IdleMode.BRAKE;
        config.gearRatio = STEER_GEAR_RATIO;
        config.closedLoopContinuousWrap = true;
        config.remoteSensorDeviceID = encoder.getDeviceID();
        config.rotorToSensorRatio = STEER_GEAR_RATIO;
        config.slot = new MotorProperties.Slot(1, 0, 0);
        config.simulationSlot = new MotorProperties.Slot(1, 0, 0, 0, 0, 0);
        config.simulationProperties = new SimProperties.Slot(
                SimProperties.SimulationType.SIMPLE_MOTOR,
                DCMotor.getKrakenX60(1),
                STEER_GEAR_RATIO,
                0.001
        );

        motor.configure(config);
        motor.setupSignalUpdates(MotorSignal.POSITION_AND_VELOCITY);
    }

    public static void configureEncoder(Encoder encoder, Motor steerMotor, double offsetRotations) {
        final EncoderConfiguration config = new EncoderConfiguration();
        config.offsetRotations = offsetRotations;
        config.invert = false;
        config.sensorRange = EncoderProperties.SensorRange.ZERO_TO_ONE;

        encoder.configure(config);
        encoder.setSimulatedEncoderPositionSource(steerMotor::getSystemPosition);
        encoder.setSimulatedEncoderVelocitySource(steerMotor::getSystemVelocity);
        encoder.setupSignalUpdates(EncoderSignal.POSITION);
    }
}
