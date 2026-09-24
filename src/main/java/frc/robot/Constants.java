// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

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

  public static class SwerveConstants {

    public static final String canBusName = "Drivetrain";
    public static final int pigeonId = 13; // matches existing GyroIOPigeon2

    // Gear Ratio (MK4n L3)
    public static final double driveReduction = 5.36; // was 5.35, corrected to exact MK4n L3 value
    public static final double steerReduction = 18.75; // already correct for MK4n

    /* Steer Motor PID Values -- TODO: re-tune once running on Kraken X44 */
    public static final double angleKP = 25;
    public static final double angleKI = 0;
    public static final double angleKD = 0;
    public static final double angleKS = 0.45;

    /* Drive Motor PID Values -- TODO: re-tune once running on Kraken X60 */
    public static final double driveKP = 0.01;
    public static final double driveKI = 0.0;
    public static final double driveKD = 0.0;

    /* Drive Motor Characterization Values -- TODO: re-run SysId on actual robot */
    public static final double driveKS = 0.156;
    public static final double driveKV = 0.60;
    public static final double driveKA = 0.1;

    public static final Slot0Configs intrinsicsD =
        new Slot0Configs().withKP(driveKP).withKD(driveKD).withKV(driveKV).withKS(driveKS).withKA(driveKA);
    public static final Slot0Configs instrinsicsS =
        new Slot0Configs().withKP(angleKP).withKD(angleKD).withKS(angleKS);

    public record SwerveModuleConstants(
        int driveMotorID,
        int angleMotorID,
        int canCoderID,
        double angleOffset,
        boolean invertEncoder,
        boolean invertDrive,
        boolean invertSteer) {}

    // Mod0-Mod3 stay as-is for now -- CAN IDs and angleOffsets get re-verified
    // once we physically wire and zero the new modules. Leave untouched until then.

    public static final double trackWidth = 0.632177;
    public static final double wheelBase = 0.62081;
    public static final SwerveDriveKinematics swerveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
            new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
            new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0),
            new Translation2d(-wheelBase / 2.0, trackWidth / 2.0));

    public static final double DRIVE_BASE_RADIUS =
        Math.sqrt(wheelBase * wheelBase / 4 + trackWidth * trackWidth / 4);
    public static final double WheelRadius = 0.0508; // 2 in, matches MK4n wheel

    // Filled in: theoretical max speed from Kraken X60 free speed (6000 RPM) / drive ratio
    public static final double wheelCircumference = 2.0 * Math.PI * WheelRadius;
    public static final double maxLinearSpeed =
        (100.0 / driveReduction) * wheelCircumference; // ~5.95 m/s theoretical ceiling
    public static final double maxAngularSpeed = maxLinearSpeed / DRIVE_BASE_RADIUS;

    public static final double odometryConstant = 0;
    public static final double maxAccel = 0;
    public static final double maxJerk = 1.2;
    public static final double collisionMultiplier = 0.1;
    public static final double kAccel = 0.05;
    public static final double kMovement = 0.45;
  }
}
