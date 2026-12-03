// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.Constants.DriveConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ModuleConstants;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;

/**
 * The swerve drivetrain: four Modules + a gyro. Turns a desired robot speed into module setpoints,
 * and tracks where the robot is on the field (pose estimator). Module order is always FL, FR, BL,
 * BR.
 */
public class Drive extends SubsystemBase {
  /**
   * Held while reading sensors. The odometry thread (Phase 8) takes it while writing samples, so we
   * never read half-written data.
   */
  public static final Lock odometryLock = new ReentrantLock();

  private final GyroIO gyroIO;
  private final GyroIO.GyroIOInputs gyroInputs = new GyroIO.GyroIOInputs();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using wheel odometry for heading.", AlertType.kError);

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(kModuleTranslations);
  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private final SwerveModulePosition[] lastModulePositions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };
  private final SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.kZero);

  // ---------------- Logging (NetworkTables, read by AdvantageScope) ----------------
  private final Field2d field = new Field2d();
  private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
  private final StructArrayPublisher<SwerveModuleState> measuredStatesPub =
      nt.getStructArrayTopic("SwerveStates/Measured", SwerveModuleState.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> setpointsPub =
      nt.getStructArrayTopic("SwerveStates/Setpoints", SwerveModuleState.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> setpointsOptimizedPub =
      nt.getStructArrayTopic("SwerveStates/SetpointsOptimized", SwerveModuleState.struct)
          .publish();
  private final StructPublisher<Pose2d> posePub =
      nt.getStructTopic("Odometry/Robot", Pose2d.struct).publish();
  private final StructPublisher<ChassisSpeeds> measuredSpeedsPub =
      nt.getStructTopic("SwerveChassisSpeeds/Measured", ChassisSpeeds.struct).publish();
  private final BooleanPublisher gyroConnectedPub =
      nt.getBooleanTopic("Gyro/Connected").publish();
  private final DoubleArrayPublisher driveCurrentPub =
      nt.getDoubleArrayTopic("SwerveModules/DriveCurrentAmps").publish();
  private final DoubleArrayPublisher steerCurrentPub =
      nt.getDoubleArrayTopic("SwerveModules/SteerCurrentAmps").publish();
  private final DoubleArrayPublisher driveVoltsPub =
      nt.getDoubleArrayTopic("SwerveModules/DriveAppliedVolts").publish();
  private final DoubleArrayPublisher steerVoltsPub =
      nt.getDoubleArrayTopic("SwerveModules/SteerAppliedVolts").publish();

  /** Pass the real or simulated IO for the gyro and each module, in FL, FR, BL, BR order. */
  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    ModuleIO[] ios = {flModuleIO, frModuleIO, blModuleIO, brModuleIO};
    for (int i = 0; i < 4; i++) {
      modules[i] = new Module(ios[i], ModuleConstants.kAllModules[i]);
    }
    SmartDashboard.putData("Field", field);
    // TODO Phase 7: AutoBuilder.configure(...) for PathPlanner.
    // TODO Phase 8: PhoenixOdometryThread.getInstance().start();
  }

  @Override
  public void periodic() {
    // 1) Read every sensor while holding the lock.
    odometryLock.lock();
    gyroIO.updateInputs(gyroInputs);
    for (Module module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // 2) Robot disabled -> no motor output.
    if (DriverStation.isDisabled()) {
      for (Module module : modules) {
        module.stop();
      }
      setpointsPub.set(new SwerveModuleState[] {});
      setpointsOptimizedPub.set(new SwerveModuleState[] {});
    }

    // 3) Feed every odometry sample into the pose estimator.
    int sampleCount = Integer.MAX_VALUE;
    for (Module module : modules) {
      sampleCount = Math.min(sampleCount, module.getOdometryTimestamps().length);
    }
    if (gyroInputs.connected) {
      sampleCount = Math.min(sampleCount, gyroInputs.odometryYawPositions.length);
    }
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();

    for (int i = 0; i < sampleCount; i++) {
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int m = 0; m < 4; m++) {
        modulePositions[m] = modules[m].getOdometryPositions()[i];
        moduleDeltas[m] =
            new SwerveModulePosition(
                modulePositions[m].distanceMeters - lastModulePositions[m].distanceMeters,
                modulePositions[m].angle);
        lastModulePositions[m] = modulePositions[m];
      }

      if (gyroInputs.connected) {
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // No gyro (sim, or it unplugged): work out how much we turned from the wheels.
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }

    // 4) Alerts and logging.
    gyroDisconnectedAlert.set(!gyroInputs.connected && RobotBase.isReal());
    log();
  }

  /**
   * Drives at the given robot-relative speeds.
   *
   * @param speeds vx, vy in m/s (+X forward, +Y left), omega in rad/s (CCW positive)
   */
  public void runVelocity(ChassisSpeeds speeds) {
    // Correct for the robot curving while it translates and rotates during one 20 ms loop.
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, TimedRobot.kDefaultPeriod);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    // If any wheel would go faster than possible, scale them all down together.
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, kMaxLinearSpeedMetersPerSec);

    setpointsPub.set(setpointStates);
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]); // optimizes setpointStates[i] in place
    }
    setpointsOptimizedPub.set(setpointStates);
  }

  /** Runs every module straight ahead at a fixed voltage (feedforward characterization). */
  public void runCharacterization(double volts) {
    for (Module module : modules) {
      module.runCharacterization(volts);
    }
  }

  /** Stops driving (modules hold their current angle). */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /** Stops and turns the modules into an X, so the robot is hard to push. */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = kModuleTranslations[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Measured module states (speed + angle), FL, FR, BL, BR. */
  public SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Measured module positions (distance + angle), FL, FR, BL, BR. */
  public SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  /** Measured robot-relative speeds. */
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Wheel positions in radians, for wheel-radius characterization. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Average wheel speed in rad/s, for feedforward characterization. */
  public double getFFCharacterizationVelocity() {
    double sum = 0.0;
    for (Module module : modules) {
      sum += module.getFFCharacterizationVelocity();
    }
    return sum / 4.0;
  }

  /** Where the robot thinks it is on the field. */
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Robot heading on the field. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Tells the pose estimator where the robot is (start of auto, heading reset). */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a vision pose (used later, Phase 10). */
  public void addVisionMeasurement(
      Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> visionStdDevs) {
    poseEstimator.addVisionMeasurement(visionRobotPose, timestampSeconds, visionStdDevs);
  }

  public double getMaxLinearSpeedMetersPerSec() {
    return kMaxLinearSpeedMetersPerSec;
  }

  public double getMaxAngularSpeedRadPerSec() {
    return kMaxAngularSpeedRadPerSec;
  }

  /** Publishes everything AdvantageScope needs. Called at the end of periodic(). */
  private void log() {
    Pose2d pose = getPose();
    field.setRobotPose(pose);
    posePub.set(pose);
    measuredStatesPub.set(getModuleStates());
    measuredSpeedsPub.set(getChassisSpeeds());
    gyroConnectedPub.set(gyroInputs.connected);

    double[] driveAmps = new double[4];
    double[] steerAmps = new double[4];
    double[] driveVolts = new double[4];
    double[] steerVolts = new double[4];
    for (int i = 0; i < 4; i++) {
      ModuleIO.ModuleIOInputs in = modules[i].getInputs();
      driveAmps[i] = in.driveCurrentAmps;
      steerAmps[i] = in.steerCurrentAmps;
      driveVolts[i] = in.driveAppliedVolts;
      steerVolts[i] = in.steerAppliedVolts;
    }
    driveCurrentPub.set(driveAmps);
    steerCurrentPub.set(steerAmps);
    driveVoltsPub.set(driveVolts);
    steerVoltsPub.set(steerVolts);
  }
}
