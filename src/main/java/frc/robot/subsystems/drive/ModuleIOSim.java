// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.Constants.ModuleConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.ModuleConstants.ModuleConfig;

/**
 * Simulated swerve module: a Kraken X60 drive and a Kraken X44 steer, each modeled with a
 * DCMotorSim. PID runs here on the roboRIO side (on the real robot it runs inside the TalonFX).
 */
public class ModuleIOSim implements ModuleIO {
  private final DCMotorSim driveSim;
  private final DCMotorSim steerSim;

  private final PIDController driveController = new PIDController(kSimDriveKp, 0.0, 0.0);
  private final PIDController steerController = new PIDController(kSimSteerKp, 0.0, kSimSteerKd);

  private boolean driveClosedLoop = false;
  private boolean steerClosedLoop = false;
  private double driveFeedforwardVolts = 0.0;
  private double driveAppliedVolts = 0.0;
  private double steerAppliedVolts = 0.0;

  /**
   * @param config this module's config. Not needed in sim (no CAN IDs), but taking it keeps the
   *     sim and real constructors identical.
   */
  public ModuleIOSim(ModuleConfig config) {
    driveSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                kDriveMotor, kSimDriveInertiaKgMetersSq, kDriveGearRatio),
            kDriveMotor);
    steerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                kSteerMotor, kSimSteerInertiaKgMetersSq, kSteerGearRatio),
            kSteerMotor);

    // -180° and +180° are the same angle, so the steer PID takes the short way around.
    steerController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // 1) Decide the voltage for each motor.
    if (driveClosedLoop) {
      driveAppliedVolts =
          driveFeedforwardVolts
              + driveController.calculate(driveSim.getAngularVelocityRadPerSec());
    } else {
      driveController.reset();
    }
    if (steerClosedLoop) {
      steerAppliedVolts = steerController.calculate(steerSim.getAngularPositionRad());
    } else {
      steerController.reset();
    }

    // 2) A real battery can't give more than ~12 V.
    driveAppliedVolts =
        MathUtil.clamp(
            driveAppliedVolts, -kDriveMotor.nominalVoltageVolts, kDriveMotor.nominalVoltageVolts);
    steerAppliedVolts =
        MathUtil.clamp(
            steerAppliedVolts, -kSteerMotor.nominalVoltageVolts, kSteerMotor.nominalVoltageVolts);

    // 3) Step the physics forward by one loop (20 ms).
    driveSim.setInputVoltage(driveAppliedVolts);
    steerSim.setInputVoltage(steerAppliedVolts);
    driveSim.update(TimedRobot.kDefaultPeriod);
    steerSim.update(TimedRobot.kDefaultPeriod);

    // 4) Copy the simulated readings into the inputs object.
    inputs.driveConnected = true;
    inputs.drivePositionRad = driveSim.getAngularPositionRad();
    inputs.driveVelocityRadPerSec = driveSim.getAngularVelocityRadPerSec();
    inputs.driveAppliedVolts = driveAppliedVolts;
    inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());

    inputs.steerConnected = true;
    inputs.steerEncoderConnected = true;
    inputs.steerAbsolutePosition = new Rotation2d(steerSim.getAngularPositionRad());
    inputs.steerPosition = new Rotation2d(steerSim.getAngularPositionRad());
    inputs.steerVelocityRadPerSec = steerSim.getAngularVelocityRadPerSec();
    inputs.steerAppliedVolts = steerAppliedVolts;
    inputs.steerCurrentAmps = Math.abs(steerSim.getCurrentDrawAmps());

    // 5) In sim there is exactly one odometry sample per loop.
    inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
    inputs.odometrySteerPositions = new Rotation2d[] {inputs.steerPosition};
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    driveClosedLoop = false;
    driveAppliedVolts = volts;
  }

  @Override
  public void setSteerOpenLoop(double volts) {
    steerClosedLoop = false;
    steerAppliedVolts = volts;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveClosedLoop = true;
    // Feedforward: volts we already know we need for this speed (friction + speed).
    driveFeedforwardVolts =
        kSimDriveKs * Math.signum(velocityRadPerSec) + kSimDriveKvVoltSecPerRad * velocityRadPerSec;
    driveController.setSetpoint(velocityRadPerSec);
  }

  @Override
  public void setSteerPosition(Rotation2d rotation) {
    steerClosedLoop = true;
    steerController.setSetpoint(rotation.getRadians());
  }
}
