package frc.robot.simulation;

import frc.robot.Constants.SimConsts;

import org.wpilib.system.RobotController;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.ctre.phoenix6.sim.CANcoderSimState;

public class CANCoderWithSim extends CoreCANcoder {
    @SuppressWarnings("unused")
    private final String m_name;
    private final TalonFXWithSim m_talonFx;
    private final CANcoderSimState m_encoderSimState;

    public CANCoderWithSim(String name, int canId, TalonFXWithSim talonFx) {
        super(canId, new CANBus());

        m_name = name;
        m_talonFx = talonFx;

        m_encoderSimState = getSimState();
        m_encoderSimState.setSupplyVoltage(Volts.of(SimConsts.batteryVoltage));

        SimulationContext.allCanCoder.add(this);
    }

    public void simPeriodic() {
        m_encoderSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        m_encoderSimState.setRawPosition(
            m_talonFx.getPosition().getValueAsDouble() /
            m_talonFx.m_gearRatio);
    }
}
