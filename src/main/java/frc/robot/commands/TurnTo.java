package frc.robot.commands;

import org.wpilib.command2.Command;
import frc.robot.subsystems.SwerveDrive;

public class TurnTo extends Command
{

    public SwerveDrive swerveDrive;
    public double targetDegree;
    public double errorTolerance;
    // returns whether the turnToDegree is at the setpoint or not
    public boolean finished = false;

    public TurnTo(SwerveDrive swerveDrive, double targetDegree, double errorTolerance)
    {
        this.swerveDrive = swerveDrive;
        this.targetDegree = targetDegree;
        this.errorTolerance = errorTolerance;
    }

    public void initialize()
    {

    }

    public void execute()
    {
        finished = swerveDrive.TurnToDegree(targetDegree, errorTolerance);
    }

    public boolean isFinished()
    {
        return finished;
    }
    
    public void end()
    {

    }

}
