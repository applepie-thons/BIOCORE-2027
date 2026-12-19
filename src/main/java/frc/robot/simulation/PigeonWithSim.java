package frc.robot.simulation;

import java.util.function.DoubleSupplier;

import frc.robot.Constants.SimConsts;

import org.wpilib.system.RobotController;
import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.Radians;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.core.CorePigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;

public class PigeonWithSim extends CorePigeon2 {
    @SuppressWarnings("unused")
    private final String m_name;
    private final DoubleSupplier m_getCurrRadPerSec;
    private final Pigeon2SimState m_gyroSimState;

    // getCurrRadPerSec returns a CCW positive value.
    public PigeonWithSim(String name, int canId, DoubleSupplier getCurrRadPerSec) {
        super(canId, new CANBus());

        m_name = name;
        m_getCurrRadPerSec = getCurrRadPerSec;

        m_gyroSimState = getSimState();
        m_gyroSimState.setSupplyVoltage(Volts.of(SimConsts.batteryVoltage));
        SimulationContext.pigeon = this;
    }

    public void simPeriodic() {
        m_gyroSimState.setSupplyVoltage(RobotController.getBatteryVoltage());

        double currRadPerSec = m_getCurrRadPerSec.getAsDouble();
        Angle changeInRadians = Radians.of((currRadPerSec * SimConsts.loopTimeSec));

        m_gyroSimState.setRawYaw(getYaw().getValue().plus(changeInRadians));
        m_gyroSimState.setAngularVelocityZ(Math.toRadians(currRadPerSec));
    }
}
