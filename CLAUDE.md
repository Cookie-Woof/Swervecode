# CLAUDE.md — SwerveCode2 (Team 4338)

This file is the **single source of truth** for this project: what we're building, how the code is organized, the full task list, and a dated progress log.
**Claude: read this file at the start of every session and update it at the end of every session.**

---

## 1. Project Overview

| Item | Value |
|---|---|
| Team | 4338 |
| Framework | WPILib 2026 (GradleRIO 2026.2.1), Java 17 |
| Template | Command-based (`TimedRobot` + `CommandScheduler`) — **no AdvantageKit** |
| Controller | roboRIO |
| Swerve modules | SDS **MK4n**, **L3+** drive gearing, 4" wheels |
| Drive motor | **Kraken X60** (TalonFX, Phoenix 6) |
| Steer motor | **Kraken X44** (TalonFX, Phoenix 6) |
| Absolute encoder | CTRE CANcoder (one per module) |
| Gyro | **Pigeon 2.0** |
| CAN | Everything on a **CANivore** (CAN FD) |
| Autos | **PathPlanner** |
| Simulation | WPILib `DCMotorSim` per module first → maple-sim later |

**Goal:** a swerve drive that runs identically in desktop simulation and on the real robot, built in phases so it is fully working in sim *before* we touch hardware.

**Current state (2026-12-03):** started from a blank WPILib Command Robot template. Only `Main.java`, `Robot.java`, empty `RobotContainer.java`. Vendordeps: `WPILibNewCommands`, Phoenix 6 26.3.1, PathPlannerLib 2026.1.2 (AdvantageKit + REVLib also downloaded but not committed — see §9). Desktop sim enabled in `build.gradle`. Git repo initialized 2026-12-03 (branch `main`), pushed to GitHub. Done so far: `Constants`, `ModuleIO`, `ModuleIOSim`, `Module`, `GyroIO`, `Drive` (not yet constructed in `RobotContainer`).

---

## 2. How We Work (rules for Claude & the team)

1. **Update this file every session**: tick tasks (`- [x]`), add a dated entry to the Progress Log (§8), add new problems to Open Questions (§9).
2. **No magic numbers.** Every physical/tuning value lives in `Constants.java`, with units in the name (`kWheelRadiusMeters`, `kDriveGearRatio`, `kMaxSpeedMetersPerSec`). Code references the constant, never a literal.
3. **Units discipline.** Phoenix 6 speaks *rotations* and *rotations/sec*; WPILib kinematics speaks *meters, m/s, radians*. Convert **only** inside the IO classes (`ModuleIOTalonFX`, `ModuleIOSim`). Write the units of every PID/FF gain next to it in a comment.
4. **Real/Sim split.** Hardware access only lives in `*IOTalonFX` / `*IOPigeon2`. Sim lives in `*IOSim`. `Drive`, `Module` and commands never touch a TalonFX directly.
5. **Module order is always FL, FR, BL, BR** — in constants, arrays, kinematics, and logging. Never mix.
6. **Coordinate convention (WPILib):** +X forward, +Y left, CCW-positive rotation.
7. **Small steps.** Finish a phase, verify in sim, log it here, then move on.
8. Build: `./gradlew build` · Sim: `./gradlew simulateJava` (or VS Code → *WPILib: Simulate Robot Code*) · Deploy: `./gradlew deploy`.
9. View data in **AdvantageScope** (connect to sim at `localhost`) or Glass.
10. **`CODE_EXPLAINED.md`** explains every code file 20 lines at a time. Whenever a code file is added or changed, add/update its section there in the same session (line ranges must match the real file).

---

## 3. Hardware Constants Reference

✅ = verified · ⚠️ = verify against SDS / CTRE spec sheets before trusting

| Constant | Value | Status / Notes |
|---|---|---|
| Steer gear ratio (MK4n) | **18.75 : 1** | ✅ (MK4n-specific; MK4i is 150/7) — yotam62 uses 18.75 too |
| Drive gear ratio (MK4n L3+) | **5.36 : 1** | ⚠️ confirm on SDS MK4n page (L1+ 7.13, L2+ 5.90, L3+ 5.36) |
| Wheel diameter | 4 in (0.1016 m) | nominal; radius 0.0508 m. **Measure with wheel-radius characterization** (worn tread is smaller) |
| Kraken X60 free speed | ~6000 RPM (~5800 RPM with FOC) | ⚠️ |
| Theoretical max speed | 6000/60 ÷ 5.36 × π × 0.1016 ≈ **5.9 m/s** | ⚠️ derived — compute in code from constants, don't hard-code |
| Kraken X44 motor model | `DCMotor.getKrakenX44(1)` | ✅ exists in WPILib 2026 (compiles) |
| Kraken X60 motor model | `DCMotor.getKrakenX60Foc(1)` / `getKrakenX60(1)` | ✅ exists in WPILib |
| Sim drive inertia | 0.025 kg·m² | from 6328 template |
| Sim steer inertia | 0.004 kg·m² | from 6328 template |
| Odometry frequency | **250 Hz** (CANivore / CAN FD) | 6328 uses 250 on CAN FD, 100 on RIO bus |
| Track width / wheelbase | TBD | measure center-of-wheel to center-of-wheel |
| CANivore name | TBD | must match the name set in Tuner X |
| CAN IDs (drive/steer/CANcoder ×4, Pigeon) | TBD | placeholders until robot is wired |
| CANcoder magnet offsets | TBD | set during bring-up (Phase 9) |
| Robot mass / MOI / bumper size | TBD | needed for PathPlanner `RobotConfig` |
| Drive stator current limit | start ~80 A, later = measured slip current | |
| Steer stator current limit | ~40 A | |

---

## 4. Target Architecture

```
src/main/java/frc/robot/
  Main.java
  Robot.java                  TimedRobot; starts DataLogManager; runs CommandScheduler
  RobotContainer.java         builds Drive (real vs sim via RobotBase.isReal()), controller bindings, auto chooser
  Constants.java              DriveConstants, ModuleConstants (FL/FR/BL/BR records), OIConstants, AutoConstants
  subsystems/drive/
    Drive.java                SubsystemBase: kinematics, SwerveDrivePoseEstimator, runVelocity(), stop(), stopWithX(),
                              getPose()/setPose(), getChassisSpeeds(), PathPlanner AutoBuilder config, Field2d, logging
    Module.java               wraps one ModuleIO; runSetpoint() = optimize + cosineScale; positions/states in meters
    ModuleIO.java             interface + ModuleIOInputs class (positions, velocities, volts, amps, connected, odometry samples)
    ModuleIOTalonFX.java      Phoenix 6: X60 drive (VelocityVoltage), X44 steer (PositionVoltage, CANcoder feedback)
    ModuleIOSim.java          two DCMotorSims (X60 drive, X44 steer), PID + FF, ±12 V clamp
    GyroIO.java               interface + GyroIOInputs (connected, yaw, yawVelocity, odometry samples)
    GyroIOPigeon2.java        Pigeon 2.0 on CANivore
    PhoenixOdometryThread.java  250 Hz thread, BaseStatusSignal.waitForAll, timestamped sample queues
  commands/
    DriveCommands.java        joystickDrive, joystickDriveAtAngle, feedforwardCharacterization, wheelRadiusCharacterization
```

**Real vs Sim selection** (in `RobotContainer`):
```java
if (RobotBase.isReal()) {
  drive = new Drive(new GyroIOPigeon2(), new ModuleIOTalonFX(FL), new ModuleIOTalonFX(FR), ...);
} else {
  drive = new Drive(new GyroIO() {}, new ModuleIOSim(FL), new ModuleIOSim(FR), ...);
}
```
In sim the gyro is an empty `GyroIO`, so `Drive` falls back to integrating heading from module deltas (`kinematics.toTwist2d`). This is exactly how 6328 does it.

**Logging (no AdvantageKit):** `DataLogManager.start()` + `DriverStation.startDataLog(...)`, and publish key data with NetworkTables **struct publishers** (`StructArrayPublisher<SwerveModuleState>`, `StructPublisher<Pose2d>`, `StructPublisher<ChassisSpeeds>`). AdvantageScope reads these natively from NT (live) or from the `.wpilog` file.
Topics to publish: `SwerveStates/Measured`, `SwerveStates/Setpoints`, `SwerveStates/SetpointsOptimized`, `Odometry/Robot`, `SwerveChassisSpeeds/Measured`, `Gyro/Connected`, per-module currents/volts.

---

## 5. Reference Notes

### 5.1 Mechanical Advantage (6328) — AdvantageKit TalonFX Swerve template
Source: https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template
Code: https://github.com/Mechanical-Advantage/AdvantageKit/tree/main/template_projects/sources/talonfx_swerve

We are **not** using AdvantageKit, but we copy its structure and techniques:
- **IO layer**: `ModuleIO`/`GyroIO` interfaces with an inputs object filled once per loop by `updateInputs(inputs)`; the rest of the code only reads the inputs. (We keep the pattern, minus `@AutoLog`/`Logger.processInputs`.)
- **`Drive.runVelocity(speeds)`**: `ChassisSpeeds.discretize(speeds, 0.02)` → `kinematics.toSwerveModuleStates` → `SwerveDriveKinematics.desaturateWheelSpeeds(states, maxSpeed)` → each `Module.runSetpoint`.
- **`Module.runSetpoint(state)`**: `state.optimize(getAngle())` → `state.cosineScale(currentAngle)` → `io.setDriveVelocity(speed / wheelRadius)` + `io.setTurnPosition(state.angle)`.
- **High-frequency odometry** (`PhoenixOdometryThread`): singleton daemon thread; on CAN FD uses `BaseStatusSignal.waitForAll(2.0 / ODOMETRY_FREQUENCY, signals)`; timestamp = `Timer.getFPGATimestamp()` − average signal latency; samples pushed into `ArrayBlockingQueue(20)`s under `Drive.odometryLock`. `Drive.periodic()` drains them and calls `poseEstimator.updateWithTime(t[i], gyro[i], modulePositions[i])` **per sample**.
- **Gyro fallback**: if gyro disconnected (or sim), integrate yaw from `kinematics.toTwist2d(moduleDeltas)`.
- **Health**: `Debouncer(0.5, kFalling)` on connection status; `BaseStatusSignal.setUpdateFrequencyForAll(...)` with odometry signals at 250 Hz and everything else at 50 Hz; `ParentDevice.optimizeBusUtilizationForAll(...)`.
- **Steer config**: `FeedbackSensorSource = FusedCANcoder` (Phoenix Pro) or `RemoteCANcoder`; `RotorToSensorRatio = steerGearRatio`; `ClosedLoopGeneral.ContinuousWrap = true`.
- **Drive config**: `SensorToMechanismRatio = driveGearRatio`, brake mode, stator limit = slip current.
- **ModuleIOSim**: `LinearSystemId.createDCMotorSystem(motor, inertia, gearRatio)` → `DCMotorSim`; drive = PID + `kS·sign(v) + kV·v` FF; turn = PID with `enableContinuousInput(-π, π)`; `update(0.02)`; clamp ±12 V. Sim gains: drive kP 0.05, kV 0.91035 V·s/rot; turn kP 8.0. (**We don't use 0.91035** — it fits 6328's gearing; ours is derived: `kDriveGearRatio / kDriveMotor.KvRadPerSecPerVolt` ≈ 0.106 V/(wheel rad/s).)
- **DriveCommands**: `DEADBAND = 0.1`, magnitude deadband then square (keeps direction), omega squared with `copySign`; field-relative with π rotation flip on Red alliance; `joystickDriveAtAngle` uses `ProfiledPIDController` (kP 5.0, kD 0.4, maxVel 8, maxAccel 20).
- **Characterization**: feedforward (hold modules straight 2 s, ramp volts at 0.1 V/s, least-squares fit → print kS/kV); wheel radius (spin in place up to 0.25 rad/s, `radius = gyroDelta × driveBaseRadius / avgWheelDelta`).
- **PathPlanner**: `AutoBuilder.configure(this::getPose, this::setPose, this::getChassisSpeeds, this::runVelocity, new PPHolonomicDriveController(new PIDConstants(5,0,0), new PIDConstants(5,0,0)), PP_CONFIG, () -> alliance == Red, this)`; `RobotConfig` from mass, MOI, wheel COF 1.2, `ModuleConfig`(wheel radius, max speed, COF, `DCMotor.getKrakenX60Foc(1).withReduction(ratio)`, current limit).
- **Tuning order (from docs)**: steer PID → drive FF (kS, kV) → wheel radius → drive PID → max speed → slip current → PathPlanner PID.

### 5.2 yotam62/Sweve-code-2026-offseason
Source: https://github.com/yotam62/Sweve-code-2026-offseason

**Worth taking:**
- `RemoteCANcoder` steer feedback with `RotorToSensorRatio` + `ContinuousWrap = true`; CANcoder `AbsoluteSensorDiscontinuityPoint = 0.5`.
- Signal rates split (odometry signals fast, others 50 Hz) + `optimizeBusUtilizationForAll`.
- Real/Sim swap via `Robot.isReal()`.
- Steer control with `PositionVoltage(...).withEnableFOC(true)`.
- `build.gradle` jar backup of `src`/`vendordeps`.
- (Later) gated vision acceptance: reject if roll/pitch > 5°, yaw rate > 180°/s, or speed > 5 m/s.

**Pitfalls found there — do NOT repeat:**
- Gyro object never constructed → heading only from wheel integration on the real robot.
- `PhoenixOdometryThread` never `.start()`ed → pose estimator never updated.
- `isCANFD = true` hard-coded while devices were on the `"rio"` bus.
- Drive ratio 8.14 (that's L1, not ours); steer ratio `18.75` hard-coded as a literal instead of the constant.
- Steer motor simulated as a Kraken X60 (ours is an X44).
- kV used against rad/s in sim but rot/s on the TalonFX → 2π mismatch.
- `DriverStation.getAlliance().get()` without `isPresent()` → crash before FMS/DS connects.
- Module comment labels didn't match the kinematics order.
- Max speed hard-coded to 5.0 instead of derived from motor + gear ratio.
- `Robot extends LoggedRobot` with no logger configured.

---

## 6. Task List

### Phase 0 — Project setup
- [x] `git init`, add a `.gitignore` (WPILib default: `build/`, `bin/`, `.gradle/`, `*.wpilog`, `simgui*.json` optional), first commit
- [x] Install vendordeps: **Phoenix 6 (26.3.1)** and **PathPlannerLib (2026.1.2)** (installed 2026-12-03)
- [x] Create packages `frc.robot.subsystems.drive` (✅ created with ModuleIO) and `frc.robot.commands`
- [x] Create `Constants.java` skeleton (nested classes: `DriveConstants`, `ModuleConstants`, `OIConstants`, `AutoConstants`)
- [ ] Verify `./gradlew build` passes and the sim GUI launches (build ✅ 2026-12-03; sim GUI not yet checked)

### Phase 1 — Constants
- [x] Gear ratios: drive 5.36 (L3+ ⚠️), steer 18.75
- [x] Wheel radius 0.0508 m (placeholder until measured)
- [x] Track width, wheelbase (placeholder 0.57 m) → module translations (FL, FR, BL, BR; +X forward, +Y left) and `driveBaseRadius`
- [x] Max linear speed derived from X60 free speed, ratio and wheel radius; max angular speed = maxLinear / driveBaseRadius
- [x] Per-module record: drive ID, steer ID, CANcoder ID, encoder offset, drive inverted, steer inverted (placeholders)
- [x] CANivore name, Pigeon ID, `ODOMETRY_FREQUENCY = 250` (placeholders: "canivore", 13)
- [x] Current limits (drive stator ~80 A, steer ~40 A)
- [x] Starting gains with units: real steer/drive Slot0, sim steer/drive PID + FF
- [x] Motor models: `DCMotor.getKrakenX60Foc(1)` for drive, Kraken X44 model for steer (⚠️ check availability)
- [x] Sim inertias (drive 0.025, steer 0.004)
- [x] OI: controller port 0, deadband 0.1

### Phase 2 — Module IO + simulation
- [x] `ModuleIO` interface + `ModuleIOInputs` (drive pos rad, drive vel rad/s, drive volts/amps, turn absolute + relative `Rotation2d`, turn vel, turn volts/amps, connected flags, odometry sample arrays)
- [x] Methods: `updateInputs`, `setDriveOpenLoop(volts)`, `setSteerOpenLoop(volts)`, `setDriveVelocity(radPerSec)`, `setSteerPosition(Rotation2d)` — named **steer** (not turn) everywhere to match `Constants`
- [x] `ModuleIOSim`: drive `DCMotorSim` (X60), steer `DCMotorSim` (X44), PID + FF, ±12 V clamp, `update(0.02)`, single odometry sample per loop
- [x] `Module`: holds IO + inputs, `periodic()`, `runSetpoint` (optimize + cosineScale), `runCharacterization(volts)`, `stop()`, `getAngle()`, `getPositionMeters()`, `getVelocityMetersPerSec()`, `getPosition()`, `getState()`, odometry positions array

### Phase 3 — Gyro IO
- [x] `GyroIO` interface + `GyroIOInputs` (connected, yaw `Rotation2d`, yaw velocity rad/s, odometry yaw samples)
- [ ] `GyroIOPigeon2`: Pigeon 2.0 on CANivore, `setYaw(0)`, yaw at 250 Hz, yaw velocity at 50 Hz, registered with odometry thread
- [x] Sim: empty `GyroIO` → `Drive` integrates heading from module twists

### Phase 4 — Drive subsystem
- [x] `SwerveDriveKinematics` from module translations
- [x] `SwerveDrivePoseEstimator` + `odometryLock`
- [x] `periodic()`: update gyro + modules under lock, stop modules when disabled, per-sample pose updates, gyro fallback
- [x] `runVelocity` (discretize → states → desaturate → runSetpoint), `stop()`, `stopWithX()`
- [x] `getPose`, `setPose`, `getRotation`, `getChassisSpeeds` (measured), `getModuleStates`, `getModulePositions`
- [x] `getMaxLinearSpeedMetersPerSec`, `getMaxAngularSpeedRadPerSec`
- [x] `addVisionMeasurement(...)` passthrough (for later)
- [x] `Field2d` on SmartDashboard + NT struct publishers (see §4)
- [x] `Robot`: `DataLogManager.start()` + `DriverStation.startDataLog(DataLogManager.getLog())`

### Phase 5 — Teleop driving
- [x] `DriveCommands.joystickDrive`: deadband on magnitude, square inputs, field-relative, alliance-safe flip (`getAlliance().isPresent() && == Red`)
- [x] `DriveCommands.joystickDriveAtAngle` (ProfiledPIDController heading lock)
- [ ] `RobotContainer`: `CommandXboxController(0)`, default command = joystickDrive (`-leftY`, `-leftX`, `-rightX`)
- [ ] Bindings: X → `stopWithX`; B → reset heading to 0 (`ignoringDisable(true)`); A (hold) → drive at angle 0
- [ ] Drive in sim with keyboard / joystick (sim GUI → map keyboard to joystick 0)

### Phase 6 — Simulation validation
- [ ] AdvantageScope swerve view: measured states follow setpoints
- [ ] Robot pose moves correctly on Field2d / 2D field
- [ ] Forward stick → +X, left stick → +Y, CCW rotation → heading increases
- [ ] Top speed in sim ≈ theoretical max; no module jitter at rest
- [ ] Field-relative stays field-relative after spinning
- [ ] Tune sim gains until tracking is clean

### Phase 7 — PathPlanner autos
- [ ] `RobotConfig` (mass, MOI, wheel COF 1.2, `ModuleConfig` with X60 FOC + 5.36 reduction, current limit, module translations)
- [ ] `AutoBuilder.configure(...)` in `Drive` constructor (`PPHolonomicDriveController` 5/0/0, 5/0/0; flip for Red)
- [ ] Auto chooser (`AutoBuilder.buildAutoChooser()` → SmartDashboard) + characterization commands in the chooser
- [ ] Create a test path / auto in the PathPlanner app (`src/main/deploy/pathplanner/`)
- [ ] Run auto in sim and verify path following
- [ ] Log PathPlanner target pose / active path

### Phase 8 — Real hardware IO
- [ ] `ModuleIOTalonFX`: TalonFX drive (X60) + TalonFX steer (X44) + CANcoder on the CANivore
- [ ] Drive: `SensorToMechanismRatio = driveRatio`, brake, stator limit, Slot0 (kP, kV, kS — rot/s units), `VelocityVoltage`, `VoltageOut`
- [ ] Steer: `FusedCANcoder` (Pro) or `RemoteCANcoder`, `RotorToSensorRatio = 18.75`, `ContinuousWrap`, Slot0, `PositionVoltage`
- [ ] CANcoder: magnet offset, `AbsoluteSensorDiscontinuityPoint = 0.5`, sensor direction
- [ ] Retry-apply configs (`tryUntilOk` style, up to 5 attempts)
- [ ] Status signals: odometry ones at 250 Hz, others at 50 Hz, `optimizeBusUtilizationForAll`
- [ ] Connection `Debouncer`s + Alerts for disconnected devices
- [ ] `PhoenixOdometryThread`: 250 Hz, `waitForAll` on CAN FD, FPGA timestamp − latency, queues, **call `.start()`** in `Drive` constructor
- [ ] `GyroIOPigeon2` registered with the odometry thread

### Phase 9 — Bring-up & tuning on the real robot
- [ ] Set CAN IDs + CANivore name in Tuner X; update firmware
- [ ] Verify every device connected (no Alerts)
- [ ] Set CANcoder offsets (wheels straight, bevels same side) and update constants
- [ ] Direction checks: steer CCW → angle increases; drive forward → position increases
- [ ] Tune steer PID
- [ ] Run feedforward characterization → drive kS, kV
- [ ] Run wheel-radius characterization on carpet → `kWheelRadiusMeters`
- [ ] Tune drive kP (compare `SwerveStates/Measured` vs `SetpointsOptimized`)
- [ ] Measure real max speed and update constant
- [ ] Measure slip current (push against wall) → drive stator limit
- [ ] Tune PathPlanner translation/rotation PID on the field
- [ ] Copy tuned values back into sim gains where relevant

### Phase 10 — Later / stretch goals
- [ ] maple-sim physics (collisions, wheel slip, realistic gyro)
- [ ] Swerve setpoint generator (acceleration / skid limiting)
- [ ] Vision pose fusion (with yotam62-style gating)
- [ ] Full SysId routines (quasistatic / dynamic) + Phoenix `SignalLogger`
- [ ] Unit tests for kinematics / unit conversions (`src/test`)
- [ ] Driver features: slow mode, robot-relative toggle, snap-to-angle buttons

---

## 7. Key Decisions

| Date | Decision | Why |
|---|---|---|
| 2026-12-03 | Plain command-based, **no AdvantageKit** | Team choice; keep the code simpler |
| 2026-12-03 | Keep a 6328-style IO interface (Real/Sim) anyway | One code path for sim and real robot |
| 2026-12-03 | `DCMotorSim` first, maple-sim later | Get driving working fast, add physics after |
| 2026-12-03 | All devices on CANivore → 250 Hz odometry with `waitForAll` | CAN FD bandwidth + synchronized signals |
| 2026-12-03 | PathPlanner for autos | Same as 6328 template; well supported |

---

## 8. Progress Log

- **2026-12-03** — Researched 6328 AdvantageKit TalonFX swerve template and yotam62 repo. Created `CLAUDE.md` with architecture, references, and task list. Project is still a blank command-based template. **Next:** Phase 0.
- **2026-12-03** — Created `Constants.java` (ModuleConstants with `ModuleConfig` record + FL/FR/BL/BR placeholders, DriveConstants with derived max speed ≈ 5.76 m/s using X60 FOC free speed, OIConstants, empty AutoConstants). Confirmed `DCMotor.getKrakenX44` exists. `./gradlew build` passes. Created `CODE_EXPLAINED.md` (20-lines-at-a-time walkthrough of Main, Robot, RobotContainer, Constants). **Next:** git init + vendordeps (Phoenix 6, PathPlanner), then Phase 2 `ModuleIO`/`ModuleIOSim`.
- **2026-12-03** — Created `subsystems/drive/ModuleIO.java` (interface + `ModuleIOInputs`: drive pos/vel in wheel rad, steer as `Rotation2d`, connected flags, volts/amps, odometry sample arrays; all methods `default` no-ops). Naming decision: **steer**, not turn, in all code. Build passes; `CODE_EXPLAINED.md` updated. **Next:** `ModuleIOSim.java`.
- **2026-12-03** — Created `ModuleIOSim.java` (X60/X44 `DCMotorSim`s, roboRIO-side PID + kS/kV FF, ±nominal-volt clamp, `kDefaultPeriod` step, one odometry sample/loop). Changed `Constants.kSimDriveKvVoltSecPerRot = 0.91035` → derived `kSimDriveKvVoltSecPerRad` (old value would need ~16 V at top speed with 5.36:1; also avoids the rot-vs-rad mismatch). Build passes; `CODE_EXPLAINED.md` updated. **Next:** `Module.java`.
- **2026-12-03** — `git init` (branch `main`), added `*.wpilog` to `.gitignore`, first commit with everything so far, pushed to GitHub. **Next:** vendordeps (Phoenix 6, PathPlanner), then `Module.java`.
- **2026-12-03** — Created `subsystems/drive/Module.java` (plain class, not a subsystem; `periodic()` called by `Drive`). Converts wheel rad ↔ meters with `kWheelRadiusMeters`; `runSetpoint` = `optimize` + `cosineScale` and mutates the passed state (so `Drive` can log it as optimized); builds per-sample `SwerveModulePosition[]` for odometry; WPILib `Alert`s for disconnected drive/steer/CANcoder; characterization getters return raw wheel rad / rad/s. Build passes; `CODE_EXPLAINED.md` updated. **Next:** Phase 3 `GyroIO` (interface only — `GyroIOPigeon2` needs the Phoenix 6 vendordep), then `Drive.java`.
- **2026-12-03** — Phoenix 6 26.3.1 + PathPlannerLib 2026.1.2 vendordeps installed; build passes. Committed and pushed `Module` + vendordeps.
- **2026-12-03** — Created `GyroIO.java` (interface + `GyroIOInputs`: connected, `yawPosition`, `yawVelocityRadPerSec`, odometry yaw timestamps/positions; `updateInputs` default no-op so sim can use `new GyroIO() {}`). Build passes; `CODE_EXPLAINED.md` updated. **Next:** `Drive.java` (Phase 4; sim-only path first). `GyroIOPigeon2` waits for `PhoenixOdometryThread` (Phase 8).
- **2026-12-03** — Created `Drive.java` (SubsystemBase): kinematics, pose estimator, static `odometryLock`, per-sample odometry with gyro fallback via `toTwist2d`, `runVelocity` (discretize → desaturate → `runSetpoint`), `stop`/`stopWithX`, getters, characterization helpers, `addVisionMeasurement`, Field2d + NT struct publishers (`SwerveStates/*`, `Odometry/Robot`, `SwerveChassisSpeeds/Measured`, `Gyro/Connected`, `SwerveModules/*` per-module volts/amps). PathPlanner and odometry thread left as TODOs (Phases 7/8). Build passes; `CODE_EXPLAINED.md` updated. **Next:** `Robot.java` DataLogManager (last Phase 4 item), then `DriveCommands` + `RobotContainer` wiring (Phase 5). Committed and pushed `GyroIO` + `Drive`.
- **2026-12-03** — `Robot.java`: `DataLogManager.start()` + `DriverStation.startDataLog(...)` in the constructor, before `RobotContainer` is built (sim logs go to `logs/`, already covered by `*.wpilog` in `.gitignore`). **Phase 4 complete.** Build passes; `CODE_EXPLAINED.md` Robot section rewritten for new line numbers. **Next:** Phase 5 `commands/DriveCommands.java`, then wire `Drive` into `RobotContainer`.
- **2026-12-03** — Created `commands/DriveCommands.java`: `joystickDrive` (magnitude deadband + square, capped at 1; omega deadband + signed square; field-relative via `ChassisSpeeds.fromFieldRelativeSpeeds`; red flip with `getAlliance().orElse(Blue)`) and `joystickDriveAtAngle` (`ProfiledPIDController`, continuous input, reset in `beforeStarting`). Heading-lock gains moved to `DriveConstants` (`kAngleKp` 5.0, `kAngleKd` 0.4, 8 rad/s, 20 rad/s²). Note: WPILib 2026.2.1 `ChassisSpeeds` has **no** instance `toRobotRelative`; use static `fromFieldRelativeSpeeds`. Characterization commands deferred to Phase 7/9. Build passes; `CODE_EXPLAINED.md` updated (DriveCommands + Constants line shift). **Next:** `RobotContainer` wiring (real vs sim, default command, X/B/A bindings) → first sim drive.

---

## 9. Open Questions / To Verify

- [ ] Confirm MK4n **L3+** drive ratio (5.36:1?) on the SDS website
- [ ] Confirm Kraken X60 / X44 free speeds and stall specs from CTRE (WCP)
- [x] Does WPILib 2026 have `DCMotor.getKrakenX44()`? **Yes** (verified by build 2026-12-03)
- [ ] Do we have a **Phoenix Pro** license? (FusedCANcoder + FOC need Pro; otherwise use RemoteCANcoder and non-FOC control)
- [ ] CANivore name, all CAN IDs, Pigeon ID
- [ ] Track width / wheelbase, robot mass, MOI, bumper dimensions
- [ ] Driver controller type (Xbox assumed)
- [ ] `AdvantageKit.json` and `REVLib.json` were downloaded into `vendordeps/` too. We don't use AdvantageKit (decision §7) or REV hardware. Remove them, or keep them on purpose? (not committed for now)
