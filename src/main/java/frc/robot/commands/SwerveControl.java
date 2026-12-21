package frc.robot.commands;

import java.util.function.DoubleSupplier;

import org.wpilib.command2.Command;
import org.wpilib.math.util.MathUtil;

import frc.robot.Constants.DriveConsts;
import frc.robot.subsystems.SwerveDrive;

/**
 * Meant to be a background command that runs when no other commands are run.
 *
 * Lets the robot be controlled by a controller; basically Teleop mode.
 */
public class SwerveControl extends Command {

    private final DoubleSupplier leftJoystickX;
    private final DoubleSupplier leftJoystickY;
    private final DoubleSupplier rightJoystickX;

    private final double deadzone = 0.1;

    private SwerveDrive m_swerveDrive;

    public SwerveControl(DoubleSupplier leftJoystickX, DoubleSupplier leftJoystickY,
                         DoubleSupplier rightJoystickX, SwerveDrive drive) {
        this.leftJoystickX = leftJoystickX;
        this.leftJoystickY = leftJoystickY;
        this.rightJoystickX = rightJoystickX;

        this.m_swerveDrive = drive;

        addRequirements(drive);
    }

    @Override
    public void initialize(){

    }

    @Override
    public void execute(){

        double speedThrottle = 5;

        // See the commment above SwerveDrive.setModules() for an explanation of
        // why we set the following values like this.
        double xSpeed = leftJoystickY.getAsDouble() * (DriveConsts.maxMetersPerSecToMotorSpeed / speedThrottle);
        double ySpeed = leftJoystickX.getAsDouble() * (DriveConsts.maxMetersPerSecToMotorSpeed / speedThrottle);
        double rotSpeed = rightJoystickX.getAsDouble() * (DriveConsts.maxRadPerSecToMotorSpeed / speedThrottle);

        // Square the input for finer grain control when the stick is partially held.
        xSpeed = Math.pow(xSpeed, 2) * Math.signum(xSpeed);
        ySpeed = Math.pow(ySpeed, 2) * Math.signum(ySpeed);
        rotSpeed = Math.pow(rotSpeed, 2) * Math.signum(rotSpeed);

        // Deadzone
        double joystickMagnitude = Math.sqrt(Math.pow(leftJoystickX.getAsDouble(), 2) + Math.pow(leftJoystickY.getAsDouble(), 2));

        if(deadzone > joystickMagnitude) {
            ySpeed = 0.0;
            xSpeed = 0.0;
        }
        
        if(Math.abs(rightJoystickX.getAsDouble()) < deadzone) rotSpeed = 0.0;

        m_swerveDrive.SetModules(xSpeed, ySpeed, rotSpeed);
    }

    @Override
    public void end(boolean Interrupted) { }

    // returns false always since it is a default command and shouldn't end itself
    @Override
    public boolean isFinished() { return false; }

}
