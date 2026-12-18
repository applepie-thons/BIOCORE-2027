package frc.robot.commands;

import org.wpilib.system.Timer;
import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.command2.Command;
import frc.robot.subsystems.SwerveDrive;

public class MoveTo extends Command {
    
    public static final double stopVelocity = 0.1;

    public SwerveDrive swerveDrive;

    public double startDistance = 0.0;
    public double meters = 0.0;
    public double xDirection = 0.0;
    public double yDirection = 0.0;

    public double startRadians = 0.0;

    public boolean useVelocityLimit;
    public double velocityLimit;
    public double startTime;
    public double elapsedTime;

    public MoveTo(SwerveDrive swerveDrive, double meters, double xDirection, double yDirection, boolean useVelocityLimit) {
        this.swerveDrive = swerveDrive;
        this.meters = meters;
        this.xDirection = xDirection;
        this.yDirection = yDirection;
        this.useVelocityLimit = useVelocityLimit;
    }

    public void initialize() {
        startDistance = swerveDrive.lfModule.getDrivePosition();
        startRadians = -swerveDrive.navxMxp.getRotation2d().getRadians();
        startTime = Timer.getTimestamp();
    }

    public void execute() {

        double lfDist = swerveDrive.lfModule.getDrivePosition();
        double currentDist = lfDist - startDistance;
        double pidResult = swerveDrive.move_pid.calculate(Math.abs(currentDist), meters);
        double currentRadians = -swerveDrive.navxMxp.getRotation2d().getRadians();
        
        elapsedTime = Timer.getTimestamp() - startTime;

        // Keep the robot pointed in the angle it started at.
        double anglePidResult = swerveDrive.turn_pid_for_moving.calculate(currentRadians, startRadians);

        // smartdashboard things
        SmartDashboard.putNumber("LF Module Distance", lfDist);
        SmartDashboard.putNumber("Current Distance", currentDist);
        SmartDashboard.putNumber("Move PID Result", pidResult);
        SmartDashboard.putNumber("Move PID Error", swerveDrive.move_pid.getError());

        if (pidResult > 1.75) pidResult = 1.75;
        else if (pidResult < -1.75) pidResult = -1.75;
        
        swerveDrive.SetModules(pidResult * -xDirection, pidResult * -yDirection, anglePidResult);
        
        SmartDashboard.putNumber("yDirection", yDirection);
    }

    public boolean isFinished(){
        if(useVelocityLimit)
        {
            if(Math.abs(swerveDrive.lfModule.getDriveVelocity() ) < stopVelocity || 
                Math.abs(swerveDrive.rfModule.getDriveVelocity() ) < stopVelocity || 
                Math.abs(swerveDrive.lbModule.getDriveVelocity() ) < stopVelocity || 
                Math.abs(swerveDrive.rbModule.getDriveVelocity() ) < stopVelocity && elapsedTime > 1) return(true);
            else 
            {
                return (false);
            }
        }
        else
        {
            if(!swerveDrive.move_pid.atSetpoint())
            {
                return(false);
            }
            else
            {
                return(true);
            }
        }
    }

    public void end()
    {
        swerveDrive.SetModules(0, 0, 0);
    }
    
}
