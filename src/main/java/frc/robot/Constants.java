// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;


import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static final class ConfigConsts {
        /***************************** Swerve *****************************/
        // Shortened names for convenience:
        // * lf: left-front
        // * rf: right-front
        // * lb: left-back
        // * rb: right-back

        public static final int lfSpeedMotorId = 3;
        public static final int lfDirectionMotorId = 4;
        public static final int lfEncoderId = 5;
        public static final boolean reverseLfSpeedMotor = true;
        public static final boolean reverseLfDirectionMotor = false;
        public static final boolean reverseLfEncoder = false;
        public static final boolean reverseLfSpeedEncoder = false;

        public static final int rfSpeedMotorId = 6;
        public static final int rfDirectionMotorId = 7;
        public static final int rfEncoderId = 8;
        public static final boolean reverseRfSpeedMotor = false;
        public static final boolean reverseRfDirectionMotor = false;
        public static final boolean reverseRfEncoder = false;
        public static final boolean reverseRfSpeedEncoder = true;

        public static final int lbSpeedMotorId = 9;
        public static final int lbDirectionMotorId = 1;
        public static final int lbEncoderId = 2;
        public static final boolean reverseLbSpeedMotor = true;
        public static final boolean reverseLbDirectionMotor = false;
        public static final boolean reverseLbEncoder = false;
        public static final boolean reverseLbSpeedEncoder = false;

        public static final int rbSpeedMotorId = 0;
        public static final int rbDirectionMotorId = 10;
        public static final int rbEncoderId = 11;
        public static final boolean reverseRbSpeedMotor = false;
        public static final boolean reverseRbDirectionMotor = false;
        public static final boolean reverseRbEncoder = false;
        public static final boolean reverseRbSpeedEncoder = true;
  }

    public static final class ModuleConsts {
        /******************* Constants for speed wheels *******************/
        public static final double wheelDiameterMeters = Units.inchesToMeters(4);

        // From this link. Common for all WCP Swerve modules.
        // docs.wcproducts.com/welcome/gearboxes/wcp-swerve-x2/general-info/ratio-options
        public static final double directionMotorRotationPerWheelRotation = 12.1;
        public static final double wheelRotationPerDirectionMotorRotation =
            1 / directionMotorRotationPerWheelRotation;

        // TODO: I just picked this value arbitrarily from WCP's gear ratio docs. We
        // need to figure out what value actually belongs here. See:
        // docs.wcproducts.com/welcome/gearboxes/wcp-swerve-x2/general-info/ratio-options
        public static final double speedMotorRotationPerWheelRotation = 6.2;
        public static final double wheelRotationPerSpeedMotorRotation =
            1 / speedMotorRotationPerWheelRotation;

        // A.K.A., the circumference of a wheel.
        public static final double metersPerWheelRotation = Math.PI * wheelDiameterMeters;
        public static final double speedMotorRotationToMeters = wheelRotationPerSpeedMotorRotation
                * metersPerWheelRotation;

        // "P" component of our direction PID controller.
        public static final double directionP = 0.75 / Math.PI;
    }


    public static final class DriveConsts {
        // Distance between right and left wheels.
        public static final double trackWidth = Units.inchesToMeters(22);
        // Distance between front and back wheels.
        public static final double wheelBase = Units.inchesToMeters(22);

        // NOTE: In WPILib's FRC robot coordinate system.
        //     ** +X points forward ** and
        //     ** +Y points left    **
        public static final SwerveDriveKinematics driveKinematics = new SwerveDriveKinematics(
                new Translation2d(wheelBase / 2, trackWidth / 2),    // Front left
                new Translation2d(wheelBase / 2, -trackWidth / 2),   // Front right
                new Translation2d(-wheelBase / 2, trackWidth / 2),   // Back left
                new Translation2d(-wheelBase / 2, -trackWidth / 2)); // Back right

        // The factor we divide our desired "metersPerSec" by to actually set our
        // motor's speed.
        public static final double maxMetersPerSecToMotorSpeed = 10;

        public static final double maxRadPerSecToMotorSpeed = 2 * 2 * Math.PI;
    }

    public static class SimConsts {
        public static final int batteryVoltage = 12;
        // Assume 20ms loop time.
        public static final double loopTimeSec = 0.02;

        // Values copied from what CTRE uses for their swerve code generator, see:
        // https://api.ctr-electronics.com/phoenix6/stable/java/src-html/com/ctre/phoenix6/swerve/SwerveModuleConstants.html#line-469
        // https://api.ctr-electronics.com/phoenix6/stable/java/src-html/com/ctre/phoenix6/swerve/SwerveModuleConstants.html#line-473
        public static final double speedMotorInertia = 0.035;
        public static final double directionMotorInertia = 0.01;

        public static final int pigeonCanId = 60;
    }
}
