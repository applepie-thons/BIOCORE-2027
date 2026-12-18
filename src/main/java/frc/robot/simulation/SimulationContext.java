package frc.robot.simulation;

import java.util.ArrayList;

public class SimulationContext {
    public static ArrayList<TalonFXWithSim> allTalonFx =
        new ArrayList<TalonFXWithSim>();
    public static ArrayList<CANCoderWithSim> allCanCoder =
        new ArrayList<CANCoderWithSim>();
    public static PigeonWithSim pigeon;

    public static void simPeriodic() {
        for(int i = 0; i < allTalonFx.size(); i++) {
            allTalonFx.get(i).simPeriodic();
        }
        for(int i = 0; i < allCanCoder.size(); i++) {
            allCanCoder.get(i).simPeriodic();
        }
        pigeon.simPeriodic();
    }
}
