package frc.robot.subsystems.swerve;

import com.sun.java.accessibility.util.SwingEventMonitor;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.generic.GenericSubsystem;
import frc.lib.generic.hardware.motor.Motor;


public class SwerveModule extends GenericSubsystem {
    public static SwerveModuleState state = new SwerveModuleState();
    public Motor driveMotor, steerMotor;

    public SwerveModule(Motor driveMotor, Motor steerMotor) {
        this.driveMotor = driveMotor;
        this.steerMotor = steerMotor;
    }

    public static SwerveModuleState getState() {
        return state;
    }

    public static SwerveModuleState setState(Rotation2d angle, double Mps){
        state.angle = angle;
        state.speedMetersPerSecond = Mps;
        return state;
    }

    public double getCurrent(){
        return driveMotor.getCurrent();
    }

    public double rpsToRds(){
        return driveMotor.getMotorVelocity() * 2 * Math.PI;
    }

}
