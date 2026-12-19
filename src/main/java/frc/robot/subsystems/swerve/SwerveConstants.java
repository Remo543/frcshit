package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Translation2d;
import frc.lib.generic.hardware.pigeon.Pigeon;
import frc.lib.generic.hardware.pigeon.PigeonConfiguration;
import frc.lib.generic.hardware.pigeon.PigeonFactory;
import frc.lib.generic.hardware.pigeon.PigeonSignal;

import static frc.robot.utilities.PortsConstants.SwervePorts.GYRO_PORT;

public class SwerveConstants {
    protected static final double FL_MODULE_POSITION_X = 0.381,
            FL_MODULE_POSITION_Y = 0.381,
            FR_MODULE_POSITION_X = 0.381,
            FR_MODULE_POSITION_Y = -0.381,
            RL_MODULE_POSITION_X = -0.381,
            RL_MODULE_POSITION_Y = 0.381,
            RR_MODULE_POSITION_X = -0.381,
            RR_MODULE_POSITION_Y = -0.381;

    protected static Translation2d FL_MODULE_POSITION = new Translation2d(FL_MODULE_POSITION_X, FL_MODULE_POSITION_Y);
    protected static Translation2d FR_MODULE_POSITION = new Translation2d(FR_MODULE_POSITION_X, FR_MODULE_POSITION_Y);
    protected static Translation2d RL_MODULE_POSITION = new Translation2d(RL_MODULE_POSITION_X, RL_MODULE_POSITION_Y);
    protected static Translation2d RR_MODULE_POSITION = new Translation2d(RR_MODULE_POSITION_X, RR_MODULE_POSITION_Y);

    protected static final Pigeon GYRO = PigeonFactory.createPigeon2("GYRO", GYRO_PORT);

    protected static void ConfigureGyro() {
        PigeonConfiguration configuration = new PigeonConfiguration();

        configuration.mountPoseYawDegrees = 0;
        configuration.mountPosePitchDegrees = 0;
        configuration.mountPoseRollDegrees = 0;

        GYRO.configurePigeon(configuration);

        GYRO.setupSignalUpdates(PigeonSignal.YAW);
        GYRO.setupSignalUpdates(PigeonSignal.YAW_RATE);
        GYRO.setupSignalUpdates(PigeonSignal.PITCH);
        GYRO.setupSignalUpdates(PigeonSignal.ROLL);
    }

}