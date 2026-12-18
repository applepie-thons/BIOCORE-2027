package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.smartdashboard.SmartDashboard;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import frc.robot.Constants.SimConsts;
import frc.robot.Constants.DriveConsts;
import frc.robot.Constants.ModuleConsts;
import frc.robot.simulation.TalonFXWithSim;
import frc.robot.simulation.CANCoderWithSim;

public class SwerveModule {
    private final TalonFXWithSim speedMotor;
    public final TalonFXWithSim directionMotor;
    // Tracks the current angle of motor. This retains its values over a powercycle,
    // unlike the TalonFX's builtin encoder.
    private final CANCoderWithSim absoluteEncoder;

    private final boolean reverseSpeedMotor;
    private final boolean reverseDirectionMotor;
    private final boolean reverseAbsoluteEncoder;
    private final boolean reverseSpeedEncoder;

    private final PIDController directionController;
    private TalonFXConfiguration currentLimitConfig = new TalonFXConfiguration();

    // Used to tell modules apart in SmartDashboard logging.
    String moduleName;

    public SwerveModule(String moduleName, int speedMotorId, int directionMotorId,
            int absoluteEncoderId, boolean reverseSpeedMotor,
            boolean reverseDirectionMotor, boolean reverseAbsoluteEncoder,
            boolean reverseSpeedEncoder)
    {

        this.moduleName = moduleName;

        this.speedMotor = new TalonFXWithSim(
            moduleName + " speed", speedMotorId, MotorType.KrakenX60,
            SimConsts.speedMotorInertia,
            ModuleConsts.speedMotorRotationPerWheelRotation);
        this.directionMotor = new TalonFXWithSim(
            moduleName + " direction", directionMotorId, MotorType.KrakenX44,
            SimConsts.directionMotorInertia,
            ModuleConsts.directionMotorRotationPerWheelRotation);
        this.absoluteEncoder = new CANCoderWithSim(
            moduleName + " absEncoder", absoluteEncoderId, directionMotor);

        this.reverseSpeedMotor = reverseSpeedMotor;
        this.reverseDirectionMotor = reverseDirectionMotor;
        this.reverseAbsoluteEncoder = reverseAbsoluteEncoder;
        this.reverseSpeedEncoder = reverseSpeedEncoder;

        this.directionController = new PIDController(ModuleConsts.directionP, 0, 0);
        this.directionController.enableContinuousInput(-Math.PI, Math.PI);

        this.speedMotor.setPosition(0);

        currentLimitConfig.CurrentLimits.StatorCurrentLimit = 100;
        currentLimitConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        currentLimitConfig.CurrentLimits.SupplyCurrentLimit = 55;
        currentLimitConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        currentLimitConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        for (int i = 0; i < 5; i++) {
            speedMotor.getConfigurator().apply(currentLimitConfig);
            directionMotor.getConfigurator().apply(currentLimitConfig);
        }

    }

    public double getDrivePosition() {
        double motorRotations = this.speedMotor.getPosition().getValueAsDouble();

        // Do the following unit conversion:
        // (MotorRotation) * (Meters / MotorRotation) -> (Meters)
        double meters = motorRotations * ModuleConsts.speedMotorRotationToMeters;

        int reverseFactor = (this.reverseSpeedEncoder ? -1 : 1);
        return meters * reverseFactor;
    }

    public double getDriveVelocity() {
        double motorRotationsPerSec = this.speedMotor.getVelocity().getValueAsDouble();

        // Do the following unit conversion:
        // (MotorRotation / Sec) * (Meters / MotorRotation) -> (Meters / Sec)
        double metersPerSec = motorRotationsPerSec * ModuleConsts.speedMotorRotationToMeters;

        int reverseFactor = (this.reverseSpeedEncoder ? -1 : 1);
        return metersPerSec * reverseFactor;
    }

    public double getAbsoluteEncoderRad() {
        double angleRad = this.absoluteEncoder.getAbsolutePosition().getValue().baseUnitMagnitude();
        return (this.reverseAbsoluteEncoder ? -angleRad : angleRad);
    }

    public SwerveModuleState getModuleState() {
        return new SwerveModuleState(
                getDriveVelocity(), new Rotation2d(getAbsoluteEncoderRad()));
    }

    public SwerveModulePosition getModulePosition() {
        return new SwerveModulePosition(
                getDrivePosition(), new Rotation2d(getAbsoluteEncoderRad()));
    }

    public void setDesiredState(SwerveModuleState state, boolean ignoreLowSpeed) {
        // This "if" condition prevents the wheels from swinging back to their
        // neutral position when the joysticks are let go.
        if (ignoreLowSpeed && Math.abs(state.velocity) < 0.02) {
            stop();
            return;
        }

        state.optimize(getModuleState().angle);

        // The SwerveDriveKinematics page of WPILib says that this improves the "skew"
        // of swerve drive when changing direction. It does this by reducing the speed of
        // a module when it's not pointing in the desired direction.
        state.velocity *= state.angle.minus(getModuleState().angle).getCos();

        double newSpeedMotorVal = state.velocity / DriveConsts.maxMetersPerSecToMotorSpeed;
        int speedReverse = reverseSpeedMotor ? -1 : 1;
        speedMotor.set(newSpeedMotorVal * speedReverse);

        double newDirectionMotorVal = directionController.calculate(
                getAbsoluteEncoderRad(), state.angle.getRadians());
        int directionReverse = reverseDirectionMotor ? -1 : 1;
        directionMotor.set(newDirectionMotorVal * directionReverse);
    }

    public void stop() {
        speedMotor.set(0);
        directionMotor.set(0);
    }

    // **************************************
    // Functions for Debugging
    // **************************************

    public void resetSpeedEncoder() {
		speedMotor.setPosition(0);
	}

    public void log() {
        SmartDashboard.putNumber( moduleName + " speed",
                                  getDrivePosition() );
        SmartDashboard.putNumber( moduleName + " velocity",
                                  getDriveVelocity() );
    }


}
