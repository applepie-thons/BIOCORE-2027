package frc.robot.simulation;

import frc.robot.Constants.SimConsts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.math.system.Models;
import static org.wpilib.units.Units.Volts;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import com.ctre.phoenix6.sim.ChassisReference;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.DutyCycleOut;

// The code here is modeled based off of CTRE's "Introduction to Simulation".
// https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html

public class TalonFXWithSim extends TalonFX {
    @SuppressWarnings("unused")
    private final String m_name;
    private final TalonFXSimState m_motorSimState;

    private final MotorType m_motorType;
    private final double m_momentOfInertia;
    public final double m_gearRatio;
    private final DCMotorSim m_motorModel;
    private final DutyCycleOut m_dutyCycle = new DutyCycleOut(0);

    // momentOfInertia - Moment of intertia in (kg * m^2). This value is
    // measure of how easy/difficult it is for an object to accelerate or
    // decelerate. A smaller value implies that the object is easy to
    // accelerate, and a large value implies it's more difficult.
    //
    // gearRatio - Expressed as the ratio (inputRotations / outputRotation).
    // For example, a value of "5" for this parameter means that for every 5
    // rotations of the motor's axle, the mechanism it's attached to will
    // rotate once.
    public TalonFXWithSim(String name, int canId, MotorType motorType,
                          double momentOfInertia, double gearRatio) {
        super(canId, new CANBus());

        m_name = name;

        m_motorSimState = getSimState();
        m_motorSimState.setSupplyVoltage(Volts.of(SimConsts.batteryVoltage));

        m_motorType = motorType;
        m_momentOfInertia = momentOfInertia;
        m_gearRatio = gearRatio;

        int numMotors = 1;
        if (m_motorType == TalonFXSimState.MotorType.KrakenX60) {
            m_motorModel = new DCMotorSim(
                Models.singleJointedArmFromPhysicalConstants(
                    DCMotor.getKrakenX60(numMotors), m_momentOfInertia, m_gearRatio),
                DCMotor.getKrakenX60(numMotors));

        } else if (m_motorType == TalonFXSimState.MotorType.KrakenX44) {
            m_motorModel = new DCMotorSim(
                Models.singleJointedArmFromPhysicalConstants(
                    DCMotor.getKrakenX44(numMotors), m_momentOfInertia, m_gearRatio),
                DCMotor.getKrakenX44(numMotors));

        } else {
            m_motorModel = null;
            assert false : "Invalid motor type";
        }

        m_motorSimState.Orientation = ChassisReference.CounterClockwise_Positive;
        m_motorSimState.setMotorType(m_motorType);

        SimulationContext.allTalonFx.add(this);
    }

    public void set(double speed) {
        setControl(m_dutyCycle.withOutput(speed));
    }

    public void simPeriodic() {
        m_motorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        Voltage motorVoltage = m_motorSimState.getMotorVoltageMeasure();

        m_motorModel.setInputVoltage(motorVoltage.in(Volts));
        m_motorModel.update(SimConsts.loopTimeSec);

        double radToRot = 1.0 / (2.0 * Math.PI);
        m_motorSimState.setRawRotorPosition(
            m_motorModel.getAngularPosition() * m_gearRatio * radToRot);
        m_motorSimState.setRotorVelocity(
            m_motorModel.getAngularVelocity() * m_gearRatio * radToRot);

        /*
        SmartDashboard.putNumber( m_name + "/Pos with gearRatio",
                                  getPosition().getValueAsDouble() / m_gearRatio );
        SmartDashboard.putNumber( m_name + "/Vel with gearRatio",
                                  getVelocity().getValueAsDouble() / m_gearRatio );
        */
    }
}