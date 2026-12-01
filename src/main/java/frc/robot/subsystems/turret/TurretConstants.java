package frc.robot.subsystems.turret;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.generic.hardware.motor.*;
import frc.lib.generic.simulation.SimProperties;
import frc.lib.generic.visualization.mechanisms.MechanismFactory;
import frc.lib.generic.visualization.mechanisms.SingleJointedArmMechanism2d;

public class TurretConstants {
    protected static final Motor TURRET_MOTOR = MotorFactory.createTalonFX("TURRET_MOTOR", 10);
    protected static final SingleJointedArmMechanism2d TURRET_MECHANISM = MechanismFactory.createSingleJointedArmMechanism("TURRET_MECHANISM",2);

    protected static final Rotation2d MAX_ANGLE = Rotation2d.fromDegrees(720);
    protected static final Rotation2d MIN_ANGLE = Rotation2d.fromDegrees(-720);

    static {
        configureArmMotor();
    }

    private static void configureArmMotor() {
        final MotorConfiguration configuration = new MotorConfiguration();

        configuration.idleMode = MotorProperties.IdleMode.BRAKE;


        configuration.slot = new MotorProperties.Slot(5, 0, 1
                , 2.9749, 0, 0.22603);

        configuration.simulationSlot = new MotorProperties.Slot(1, 0, 0.005, 11.22, 0, 0);
        configuration.simulationProperties = new SimProperties.Slot (
                SimProperties.SimulationType.ARM,
                DCMotor.getFalcon500(1),
                1,
                0.5,
                0.01,
                MIN_ANGLE,
                MAX_ANGLE,
                true
        );

        TURRET_MOTOR.configure(configuration);

        TURRET_MOTOR.setMotorEncoderPosition(0);

        TURRET_MOTOR.setupSignalUpdates(MotorSignal.CURRENT);
        TURRET_MOTOR.setupSignalUpdates(MotorSignal.POSITION);
        TURRET_MOTOR.setupSignalUpdates(MotorSignal.VOLTAGE);
        TURRET_MOTOR.setupSignalUpdates(MotorSignal.CLOSED_LOOP_TARGET);
    }

}
