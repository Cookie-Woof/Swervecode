# Code Explained — 20 Lines at a Time

This file walks through every code file in the project, **20 lines at a time**.
Each `##` section is one file. Each `###` section covers one block of lines (1–20, 21–40, …),
so you can open the file next to this one and read along.

When a file changes, its section here is updated so the line numbers stay correct.

**Files so far:**
1. [Main.java](#mainjava) — 15 lines
2. [Robot.java](#robotjava) — 80 lines
3. [RobotContainer.java](#robotcontainerjava) — 20 lines
4. [Constants.java](#constantsjava) — 155 lines
5. [ModuleIO.java](#moduleiojava) — 59 lines
6. [ModuleIOSim.java](#moduleiosimjava) — 132 lines
7. [Module.java](#modulejava) — 141 lines
8. [GyroIO.java](#gyroiojava) — 33 lines
9. [Drive.java](#drivejava) — 301 lines
10. [DriveCommands.java](#drivecommandsjava) — 123 lines

---

## Main.java
`src/main/java/frc/robot/Main.java`

### Lines 1–15
- **1–3:** License header that comes with every WPILib project.
- **5:** `package frc.robot;` — the folder/namespace this file belongs to.
- **7:** Imports `RobotBase`, the WPILib class that knows how to start a robot program.
- **9–10:** `Main` is `final` (nobody can extend it) and has a private constructor (nobody can create one).
  It exists only to hold `main`.
- **12–14:** `main` is where Java starts running. `RobotBase.startRobot(Robot::new)` tells WPILib:
  "create a `Robot` object and run it." From here on, WPILib calls the methods in `Robot.java`.
- **You should never need to change this file.**

---

## Robot.java
`src/main/java/frc/robot/Robot.java`

### Lines 1–20
- **1–11:** License, package, and imports:
  - `DataLogManager` — records data to a `.wpilog` file.
  - `DriverStation` — here used to log joystick and mode data.
  - `TimedRobot` — calls our code every 20 ms.
  - `Command` and `CommandScheduler` — the engine that runs commands.
- **13:** `Robot extends TimedRobot` — our robot runs in a loop, 50 times per second.
- **14:** `m_autonomousCommand` will hold whatever auto routine was chosen.
- **16:** `m_robotContainer` holds all subsystems, controllers and button bindings.
- **18:** The constructor runs once at startup.
- **19–20:** Comments for the next line.

### Lines 21–40
- **21:** `DataLogManager.start()` — from now on, **everything published to NetworkTables** (like
  `Drive`'s `SwerveStates/*` and `Odometry/Robot`) is also saved to a `.wpilog` file. On the roboRIO
  it goes to a USB stick if one is plugged in; in sim it goes to the project's `logs/` folder.
  Open the file in AdvantageScope after a match or a sim run. (`*.wpilog` is in `.gitignore`.)
- **23:** `DriverStation.startDataLog(...)` — also logs the joysticks and the robot mode
  (enabled/disabled, auto/teleop) into the same file, so you can see what the driver did.
- **25:** Builds the `RobotContainer`, which in turn builds everything else. It comes **after**
  logging starts, so nothing is missed.
- **28–31:** `robotPeriodic()` runs every 20 ms in **every** mode (disabled, auto, teleop, test).
  `CommandScheduler.getInstance().run()` is the heart of command-based code: it runs each subsystem's
  `periodic()`, checks button triggers, and runs active commands. Without this line nothing works.
- **33–40:** `disabledInit/Periodic/Exit` — hooks for when the robot is disabled. Empty for now.

### Lines 41–60
- **42–49:** `autonomousInit()` runs once when auto starts. It asks the `RobotContainer` which auto
  command to run and, if there is one, schedules it.
- **51–55:** `autonomousPeriodic/Exit` — empty; the scheduler already runs the auto command.
- **57–60:** `teleopInit()` runs once when the driver period starts…

### Lines 61–80
- **61–62:** …it cancels the auto command so it doesn't keep driving the robot when the driver takes over.
- **64–68:** `teleopPeriodic/Exit` — empty; driving is done by the drive subsystem's default command.
- **70–73:** `testInit()` cancels every running command so Test mode starts from a clean state.
- **75–79:** `testPeriodic/Exit` — empty.
- **80:** End of the class.

---

## RobotContainer.java
`src/main/java/frc/robot/RobotContainer.java`

### Lines 1–20
- **1–8:** License, package, imports (`Command`, `Commands` — a helper for building simple commands).
- **10–13:** The constructor. Later it will create the drive subsystem (real or simulated), the Xbox
  controller, and the auto chooser. Right now it only calls `configureBindings()`.
- **15:** `configureBindings()` is where buttons get connected to commands (e.g. X → lock wheels).
  Empty for now.
- **17–19:** `getAutonomousCommand()` is called by `Robot.autonomousInit()`. For now it returns a command
  that only prints "No autonomous command configured". Later it will return the PathPlanner auto.

---

## Constants.java
`src/main/java/frc/robot/Constants.java`

Every number the robot uses lives in this file. Rules used here:
- The **unit is in the name** (`...Meters`, `...MetersPerSec`, `...Amps`) so you never guess.
- Module order is always **FL, FR, BL, BR** (front-left, front-right, back-left, back-right).
- Coordinates: **+X = forward, +Y = left**, counter-clockwise rotation is positive.
- `TODO` marks values that are placeholders until we measure/wire the real robot.

### Lines 1–20
- **1–5:** License and package.
- **7–9:** Imports from WPILib math:
  - `Translation2d` — an (x, y) point in meters; used for where each module sits on the robot.
  - `DCMotor` — a mathematical model of a motor (free speed, stall torque…), used by the simulator
    and to calculate top speed.
  - `Units` — conversion helpers such as inches → meters.
- **11–14:** Javadoc comment describing the rules of this file.
- **15–16:** `Constants` is `final` with a private constructor: it's only a container, never an object.
- **18–20:** Start of `ModuleConstants` — values that describe **one** swerve module. Each inner class
  also has a private constructor for the same reason.

### Lines 21–40
- **22–24:** `kDriveGearRatio = 5.36` — the motor turns 5.36 times for each wheel turn
  (SDS MK4n, L3+ gearing). Marked TODO to double-check on the SDS website.
- **25–26:** `kSteerGearRatio = 18.75` — the steer motor turns 18.75 times for one full rotation of
  the module. This is specific to the MK4n.
- **27–28:** `kWheelRadiusMeters` — a 4 inch wheel has a 2 inch radius; `Units.inchesToMeters` converts
  it. Real tread wears down, so later we measure it with the wheel-radius characterization.
- **30–34:** Motor models. `getKrakenX60Foc(1)` = one Kraken X60 using FOC (the drive motor).
  `getKrakenX44(1)` = one Kraken X44 (the steer motor). The simulator uses these to know how fast and
  how strong each motor is.
- **36–40:** Current limits in amps. Drive is limited to 80 A (later lowered to the "slip current" so the
  wheels don't spin on carpet); steer to 40 A. Limits protect motors, breakers and the battery.

### Lines 41–60
- **42–46:** Simulation inertias in kg·m² — how "heavy" each mechanism feels to the simulated motor.
  Bigger number = slower to speed up.
- **47–51:** Simulation gains (only used in the simulator):
  - `kSimDriveKp` — extra volts added per unit of speed error.
  - `kSimDriveKs` — volts needed just to overcome friction (0 in sim).
  - `kSimDriveKvVoltSecPerRad` — volts needed per wheel radian/second of speed (feedforward).
    It is **calculated** from the motor model: gear ratio ÷ the motor's Kv (rad/s per volt). So at top
    wheel speed it asks for exactly ~12 V, and it updates by itself if we change gearing.
  - `kSimSteerKp` / `kSimSteerKd` — how hard the steer motor pushes toward the target angle.
  The comment after each gain states its units, because mixing radians and rotations is a classic bug.
- **53–58:** Starting gains for the real robot (loaded into the TalonFX "Slot0"). These use **Phoenix 6
  units: rotations and rotations/second**. They are starting guesses; tuning comes in bring-up.
- **60:** Section header for per-module hardware config.

### Lines 61–80
- **61–71:** Javadoc that explains every field of the record below.
- **72–79:** `record ModuleConfig(...)` — a small, read-only data holder for one module:
  its name, the CAN IDs of its drive motor, steer motor and CANcoder, the CANcoder offset
  (in rotations), and whether the drive/steer motors are inverted.
  A `record` automatically creates the constructor and getters (`config.driveId()`, etc.).

### Lines 81–100
- **81–87:** The four module configs, one per corner, with **placeholder** CAN IDs
  (FL = 1,2,3 · FR = 4,5,6 · BL = 7,8,9 · BR = 10,11,12), offset 0 and no inversion.
  These get real values once the robot is wired and calibrated in Phoenix Tuner X.
- **89–92:** `kAllModules` — the four configs in an array, **always FL, FR, BL, BR**. Code that
  creates the modules loops over this array, so the order must match the kinematics below.
- **93:** End of `ModuleConstants`.
- **95–97:** Start of `DriveConstants` — values for the **whole** drivetrain.
- **99–100:** Geometry section header and the comment for track width.

### Lines 101–120
- **101–103:** `kTrackWidthMeters` (left↔right) and `kWheelBaseMeters` (front↔back), measured from
  wheel center to wheel center. 0.57 m is a placeholder until we measure the robot.
- **105–111:** `kModuleTranslations` — where each module is relative to the center of the robot.
  Half the wheelbase forward/back (X) and half the track width left/right (Y):
  FL = (+, +), FR = (+, −), BL = (−, +), BR = (−, −). Kinematics uses this to turn
  "drive forward and spin" into four wheel speeds and angles.
- **113–115:** `kDriveBaseRadiusMeters` — straight-line distance from the robot center to a wheel,
  using `Math.hypot` (Pythagoras). Needed to convert wheel speed into turning speed.
- **117–120:** Start of the top-speed calculation (continues below).

### Lines 121–140
- **118–122 (the formula started on line 117):** `kMaxLinearSpeedMetersPerSec = motor free speed (rad/s) ÷ gear ratio × wheel radius`.
  - Motor free speed ÷ gear ratio = how fast the wheel spins (rad/s).
  - × wheel radius = how fast the wheel's surface moves (m/s).
  - With the current constants this is about **5.76 m/s**. It is calculated, not typed in, so if we
    change gearing or wheel size it updates by itself.
- **123–125:** `kMaxAngularSpeedRadPerSec` — fastest spin in place = top wheel speed ÷ drive-base radius.
- **127–129:** `kCanivoreName` — must match exactly the name given to the CANivore in Phoenix Tuner X,
  otherwise no device will be found.
- **130–131:** `kPigeonId` — CAN ID of the Pigeon 2.0 gyro (placeholder).
- **132–133:** `kOdometryFrequencyHz = 250` — how many times per second we read wheel positions and
  the gyro to track the robot's position. 250 Hz is possible because the CANivore uses fast CAN FD.
- **135–139:** **Heading-lock gains**, used by `DriveCommands.joystickDriveAtAngle` to turn the
  robot to a chosen angle:
  - `kAngleKp = 5.0` — for every radian of heading error, ask for 5 rad/s of turning.
  - `kAngleKd = 0.4` — damping, so it doesn't overshoot.
  - `kAngleMaxVelocityRadPerSec = 8` / `kAngleMaxAccelRadPerSecSq = 20` — limits on how fast it
    turns and speeds up while turning (a smooth "motion profile" instead of a jerk).
  These are the 6328 template's values.
- **140:** End of `DriveConstants`.

### Lines 141–155
- **142–144:** Start of `OIConstants` (Operator Interface).
- **146:** `kDriverControllerPort = 0` — the USB slot of the driver's controller in the Driver Station.
- **147–148:** `kDeadband = 0.1` — joystick values smaller than 10% are treated as zero, so a stick
  that doesn't center perfectly won't make the robot creep.
- **151–154:** `AutoConstants` — empty for now. In the PathPlanner phase it will hold robot mass,
  moment of inertia, wheel friction (COF 1.2) and the path-following PID gains.
- **155:** End of the `Constants` class.

---

## ModuleIO.java
`src/main/java/frc/robot/subsystems/drive/ModuleIO.java`

This file is an **interface**: a list of things a swerve module's hardware must be able to do,
without saying *how*. Two classes will implement it later:
- `ModuleIOSim` — fake motors inside the simulator.
- `ModuleIOTalonFX` — the real Kraken motors and CANcoder.

The rest of the code (`Module`, `Drive`, commands) only talks to `ModuleIO`, so it doesn't know or care
whether it's running on the real robot or in the simulator. That's how one codebase drives both.

### Lines 1–20
- **1–5:** License header and package. This file lives in `frc.robot.subsystems.drive`, the folder for
  everything that belongs to the drivetrain.
- **7:** Imports `Rotation2d`, WPILib's type for an angle. It stores the angle safely (no confusion
  between degrees and radians — you ask for `.getDegrees()` or `.getRadians()`).
- **9–16:** Javadoc explaining the idea of the interface and the **units rule**: the drive values are
  about the **wheel** (after the 5.36:1 gearing) and the steer values are about the **module** (after the
  18.75:1 gearing). The implementing classes do the motor → wheel conversion, so nobody else has to.
- **17:** `public interface ModuleIO` — the start of the interface.
- **19–20:** `ModuleIOInputs` — a class that holds **every sensor reading of one module**. Once per loop
  (every 20 ms) the hardware fills it in, and everyone else just reads it. Reading the hardware in one
  place keeps all values from the same moment and makes logging easy.

### Lines 21–40
- **21–26: Drive motor readings**
  - `driveConnected` — is the drive motor answering on the CAN bus?
  - `drivePositionRad` — how far the wheel has turned in total, in radians. Multiply by the wheel radius
    to get meters driven.
  - `driveVelocityRadPerSec` — how fast the wheel is spinning.
  - `driveAppliedVolts` / `driveCurrentAmps` — the voltage we're giving the motor and the current it
    draws. Useful for spotting problems (e.g. a jammed wheel draws lots of current).
- **28–35: Steer motor + CANcoder readings**
  - `steerConnected` / `steerEncoderConnected` — are the steer motor and the CANcoder on the bus?
  - `steerAbsolutePosition` — the angle read directly from the CANcoder. "Absolute" means it's correct
    even right after turning the robot on.
  - `steerPosition` — the angle the motor controller is using for its control loop. Normally the same
    as the absolute one; having both helps find encoder problems.
  - `steerVelocityRadPerSec`, `steerAppliedVolts`, `steerCurrentAmps` — like the drive ones.
  - `Rotation2d.kZero` is just "angle 0" as a starting value.
- **37–40: Odometry samples (start)**
  - On the real robot we read wheel positions **250 times per second**, but our main loop runs only
    **50 times per second**. So between two loops about 5 samples pile up. These arrays hold them.
  - The same index in every array is the same moment: `odometryTimestamps[2]` is the time when
    `odometryDrivePositionsRad[2]` and `odometrySteerPositions[2]` were measured.
  - `odometryTimestamps` is in seconds of the robot's FPGA clock.

### Lines 41–59
- **41–42:** The other two sample arrays: wheel positions (radians) and module angles. They start empty
  (`new double[] {}`) so nothing crashes before the first reading.
- **43:** End of `ModuleIOInputs`.
- **45–46:** `updateInputs(inputs)` — called once per loop. The real/sim class fills `inputs` with fresh
  readings.
- **48–52:** `setDriveOpenLoop(volts)` / `setSteerOpenLoop(volts)` — "just apply this voltage", with no
  feedback. Used for characterization (measuring how the robot responds to voltage) and testing.
- **54–55:** `setDriveVelocity(velocityRadPerSec)` — "spin the wheel at this speed". The motor
  controller uses PID + feedforward to hold that speed (closed loop).
- **57–58:** `setSteerPosition(rotation)` — "point the module at this angle". Also closed loop.
- **Why `default ... {}`?** Every method has an empty default body. That means a class can implement
  `ModuleIO` without writing every method, and `new ModuleIO() {}` is a valid "do-nothing" module —
  handy for testing or replaying logs.
- **59:** End of the interface.

---

## ModuleIOSim.java
`src/main/java/frc/robot/subsystems/drive/ModuleIOSim.java`

The **simulator version** of one swerve module. It implements `ModuleIO`, so the rest of the code
can't tell it apart from the real one. Instead of real motors it uses WPILib's `DCMotorSim`: a physics
model that, given a voltage, calculates how the motor and the mechanism would speed up and move.

**The big idea:** every 20 ms, `updateInputs` does 5 steps:
1. pick a voltage for each motor (PID + feedforward, or a fixed voltage),
2. clamp it to ±12 V,
3. advance the physics by 20 ms,
4. copy the results into `inputs`,
5. add one odometry sample.

### Lines 1–20
- **1–5:** License and package (same drive package as `ModuleIO`).
- **7:** `import static ...ModuleConstants.*` — lets us write `kDriveGearRatio` instead of
  `Constants.ModuleConstants.kDriveGearRatio` every time.
- **9–16:** Imports:
  - `MathUtil` — for `clamp` (keep a number between a min and max).
  - `PIDController` — WPILib's PID controller.
  - `Rotation2d` — angles.
  - `LinearSystemId` — builds the math model of a motor + gearbox + load.
  - `TimedRobot` — only for `kDefaultPeriod` (0.02 s, the loop time).
  - `Timer` — to read the current time for odometry samples.
  - `DCMotorSim` — the motor physics simulator.
  - `ModuleConfig` — the per-module record from `Constants`.
- **18–20:** Javadoc. Note: here the PID runs **on the roboRIO**. On the real robot the PID runs
  **inside the TalonFX** motor controller, which is faster.

### Lines 21–40
- **22:** `implements ModuleIO` — promises to provide the `ModuleIO` methods.
- **23–24:** One `DCMotorSim` for the drive (X60) and one for the steer (X44).
- **26–27:** Two PID controllers. Drive uses only P (`kSimDriveKp`); steer uses P and D
  (`kSimSteerKp`, `kSimSteerKd`). All gains come from `Constants`.
- **29–33:** State the class remembers between loops:
  - `driveClosedLoop` / `steerClosedLoop` — are we using PID (true) or a fixed voltage (false)?
  - `driveFeedforwardVolts` — the feedforward part of the drive voltage, computed when a new speed is requested.
  - `driveAppliedVolts` / `steerAppliedVolts` — the voltage currently given to each motor.
- **35–38:** Javadoc for the constructor. It takes a `ModuleConfig` even though the sim doesn't need
  CAN IDs, so creating a sim module and a real module looks the same:
  `new ModuleIOSim(kFrontLeft)` vs `new ModuleIOTalonFX(kFrontLeft)`.
- **39–40:** The constructor starts and begins building the drive sim.

### Lines 41–60
- **41–44 (started on line 40):** Drive sim. `createDCMotorSystem(motor, inertia, gearRatio)` builds the physics model:
  a Kraken X60, through a 5.36:1 gearbox, spinning a load with inertia 0.025 kg·m². The sim reports
  the position/speed **of the wheel** (after the gearbox) — exactly what `ModuleIO` asks for.
- **45–49:** Steer sim, the same way: Kraken X44, 18.75:1, inertia 0.004 kg·m². It reports the
  **module angle**.
- **51–52:** `enableContinuousInput(-π, π)` tells the steer PID that the angle wraps around. Without it,
  going from 170° to −170° would spin the long way (340°) instead of the short way (20°).
- **55–56:** Start of `updateInputs`, called every loop.
- **57–60:** **Step 1 — drive voltage.** If closed loop: voltage = feedforward + PID correction. The PID
  compares the target speed (set in `setDriveVelocity`) with the simulated wheel speed.

### Lines 61–80
- **61–64:** If the drive is **not** closed loop, reset the PID, so old error doesn't cause a jump when
  we switch back to PID later. `driveAppliedVolts` keeps the fixed voltage from `setDriveOpenLoop`.
- **65–69:** Same for steer: PID from the current simulated angle toward the target angle, or reset.
- **71–77:** **Step 2 — clamp.** A real battery gives about 12 V, so no motor can get more than that.
  `MathUtil.clamp(value, -12, 12)` cuts off anything outside. The 12 comes from the motor model
  (`nominalVoltageVolts`) instead of being typed in.
- **79–80:** **Step 3 — physics.** Give each sim its voltage…

### Lines 81–100
- **81–83:** …and move the simulation forward by one loop (`kDefaultPeriod` = 0.02 s). Now the sims hold
  the new position, speed and current.
- **85–90:** **Step 4 — copy readings (drive).** In sim the motor is always "connected". Position and
  speed come straight from the sim. Current uses `Math.abs` because we care about how much current,
  not its direction.
- **92–98:** Same for steer. Both `steerAbsolutePosition` and `steerPosition` get the simulated angle
  (in sim there's no difference between the CANcoder and the motor's angle).
- **100:** **Step 5 — odometry sample** (comment).

### Lines 101–120
- **101–103:** On the real robot several samples arrive per loop. In sim we make **exactly one**: the
  current time and the current wheel position and module angle, each in a 1-item array. That way
  `Drive` can use the same code for both.
- **104:** End of `updateInputs`.
- **106–110:** `setDriveOpenLoop(volts)` — turn PID off and remember the fixed voltage.
- **112–116:** `setSteerOpenLoop(volts)` — the same for steer.
- **118–120:** Start of `setDriveVelocity` — turns drive PID on.

### Lines 121–132
- **121–123:** **Feedforward.** We can predict most of the voltage a speed needs:
  `kS × sign(speed)` (to overcome friction, in the direction we're going) `+ kV × speed`.
  The PID then only has to fix the small leftover error. This is why the robot reacts quickly.
- **124:** Gives the target speed to the drive PID.
- **127–131:** `setSteerPosition(rotation)` — turn steer PID on and set the target angle in radians.
- **132:** End of the class.

---

## Module.java
`src/main/java/frc/robot/subsystems/drive/Module.java`

**One swerve module, without caring whether it's real or simulated.** It holds a `ModuleIO`
(either `ModuleIOSim` or, later, `ModuleIOTalonFX`) and does the module-level math:
- **Units:** the IO speaks *wheel radians*; kinematics speaks *meters*. `Module` multiplies by
  `kWheelRadiusMeters` (arc length = angle × radius) so `Drive` only ever sees meters.
- **Setpoints:** picks the shortest way to turn (`optimize`) and slows the wheel while it's still
  turning (`cosineScale`).
- It is **not** a subsystem. `Drive` calls `periodic()` on all four modules itself, so all four are
  read at the same moment.

### Lines 1–20
- **1–5:** License and package.
- **7:** Static import of only `kWheelRadiusMeters` — the one constant this file needs.
- **9–14:** Imports:
  - `Rotation2d` — angles.
  - `SwerveModulePosition` — distance (m) + angle: what odometry uses.
  - `SwerveModuleState` — speed (m/s) + angle: what kinematics uses.
  - `Alert` / `AlertType` — WPILib warnings that show up in the dashboard (Elastic / Shuffleboard /
    AdvantageScope) when something is wrong.
  - `ModuleConfig` — per-module record from `Constants` (we use its `name`).
- **16–20:** Javadoc summary.

### Lines 21–40
- **21:** A plain class (no `extends SubsystemBase`).
- **22:** The IO this module talks to (real or sim — `Module` doesn't know which).
- **23:** One `ModuleIOInputs` object, reused every loop. `updateInputs` fills it in.
- **24:** The module's label, `"FL"` etc.
- **26–28:** Three alerts: drive motor, steer motor, CANcoder disconnected.
- **30:** This loop's odometry samples, already converted to meters. Starts empty.
- **32–34:** Constructor: remember the IO and the name.
- **35–40:** Create the alerts with a message that names the module, e.g.
  *"Disconnected CANcoder on module FL."*, as errors (red).

### Lines 41–60
- **43–45:** `periodic()` — first thing: `io.updateInputs(inputs)` reads the motors (or steps the sim).
- **47–54:** Convert each odometry sample. The IO gives arrays of timestamps, wheel radians and angles;
  for each sample `i` we make a `SwerveModulePosition(radians × wheelRadius, angle)`. In sim there's
  one sample; on the real robot (250 Hz odometry, 50 Hz loop) there are about five.
- **56–58:** Turn each alert on if its device is **not** connected. In sim everything reports
  connected, so they stay off.
- **59:** End of `periodic()`.

### Lines 61–80
- **61–64:** Javadoc. Note: `runSetpoint` **changes the state you pass in**. After the call, the
  same object holds the optimized setpoint, so `Drive` can log it as `SetpointsOptimized`.
- **65–67:** `optimize(currentAngle)` — if the target is more than 90° away, it's faster to turn the
  other way and spin the wheel backwards. Example: at 0°, target 170° at +2 m/s becomes −10° at
  −2 m/s.
- **68–69:** `cosineScale(currentAngle)` — multiplies speed by cos(angle error). If the module is still
  45° off, it only drives at ~71% speed; at 90° off it doesn't drive at all. This stops the wheel from
  pushing the robot sideways while turning.
- **71:** Convert m/s → wheel rad/s (÷ radius) and send to the IO.
- **72:** Send the target angle.
- **75–79:** `runCharacterization(volts)` — used to measure kS/kV. Keeps the wheel pointing straight
  (0°) and applies a fixed voltage with no PID, so we can see how fast that voltage makes it go.

### Lines 81–100
- **81–85:** `stop()` — 0 V on both motors (open loop, no PID). Used when the robot is disabled.
- **87–90:** `getAngle()` — module angle from the inputs.
- **92–95:** `getPositionMeters()` — wheel radians × radius = meters rolled.
- **97–100:** `getVelocityMetersPerSec()` — wheel rad/s × radius = m/s.

### Lines 101–120
- **102–105:** `getPosition()` — meters + angle, packed for odometry.
- **107–110:** `getState()` — m/s + angle, packed for kinematics (`toChassisSpeeds`) and for logging
  `SwerveStates/Measured`.
- **112–115:** `getOdometryPositions()` — the samples built in `periodic()`.
- **117–120:** `getOdometryTimestamps()` — the matching times, straight from the inputs. `Drive` uses
  sample `i` from all four modules together with timestamp `i`.

### Lines 121–141
- **122–125:** `getWheelRadiusCharacterizationPosition()` — raw wheel radians. The wheel-radius
  routine needs **radians, not meters** (it's trying to find the radius, so it can't use it yet).
- **127–130:** `getFFCharacterizationVelocity()` — raw wheel rad/s, for fitting kS/kV.
- **132–135:** `getName()` — `"FL"` etc., for log topic names.
- **137–140:** `getInputs()` — the whole inputs object, so `Drive` can publish volts/amps per module.
- **141:** End of the class.

---

## GyroIO.java
`src/main/java/frc/robot/subsystems/drive/GyroIO.java`

The **hardware layer for the gyro**, the same pattern as `ModuleIO`: an interface plus an inputs
class. The real robot will use `GyroIOPigeon2` (Pigeon 2.0). The simulator uses an **empty**
implementation, `new GyroIO() {}`. Its `connected` stays `false`, so `Drive` knows to work out
the heading from how the wheels moved (`kinematics.toTwist2d`) instead.

### Lines 1–20
- **1–5:** License and package.
- **7:** `Rotation2d` — the only import; heading is an angle.
- **9–15:** Javadoc: who implements it, why sim uses an empty one, and the units (CCW positive,
  rad/s).
- **16:** `public interface GyroIO` — starts the interface.
- **18–19:** `GyroIOInputs` — everything read from the gyro, filled once per loop.
- **20:** `connected` — starts `false`. In sim it never changes, which triggers the wheel-based
  heading fallback in `Drive`.

### Lines 21–33
- **21:** `yawPosition` — the robot's heading (which way it's facing on the field).
- **22:** `yawVelocityRadPerSec` — how fast it's turning. Used later, e.g. to reject vision readings
  while spinning fast.
- **24–28:** Odometry samples, just like in `ModuleIO`. On the real robot the Pigeon reports yaw at
  250 Hz, so several timestamps and yaws arrive per loop. Sample `i` matches sample `i` from the
  modules, and `Drive` feeds them into the pose estimator together.
- **29:** End of the inputs class.
- **31–32:** `updateInputs` — `default` with an empty body. That's what lets sim write
  `new GyroIO() {}` without filling in any methods.
- **33:** End of the interface.

---

## Drive.java
`src/main/java/frc/robot/subsystems/drive/Drive.java`

**The drivetrain subsystem**: four `Module`s plus a gyro. It does two jobs:
1. **Driving.** It takes "go this fast in this direction while turning" (`ChassisSpeeds`) and turns it
   into a speed and angle for each wheel (`runVelocity`).
2. **Odometry.** It works out where the robot is on the field from wheel movements and the gyro
   (`SwerveDrivePoseEstimator`).

Every loop `periodic()` does 4 steps: read the sensors, stop the motors if disabled, update the pose,
log. It also publishes everything AdvantageScope needs over NetworkTables.

### Lines 1–20
- **1–5:** License and package.
- **7:** Static import of all `DriveConstants` (`kModuleTranslations`, `kMaxLinearSpeedMetersPerSec`, …).
- **9–20:** Math imports:
  - `Matrix`, `N1`, `N3` — a 3×1 matrix type, used for vision standard deviations (x, y, angle).
  - `SwerveDrivePoseEstimator` — WPILib's odometry that can also blend in vision.
  - `Pose2d`, `Rotation2d`, `Twist2d` — position + heading, angle, and a small movement (dx, dy, dθ).
  - `ChassisSpeeds` — robot speed (vx, vy, omega).
  - `SwerveDriveKinematics` — converts between robot speed and wheel states.
  - `SwerveModulePosition` / `SwerveModuleState` — per-wheel distance/speed + angle.
  - `BooleanPublisher`, `DoubleArrayPublisher` (line 21) — NetworkTables publishers.

### Lines 21–40
- **21–24:** More NetworkTables classes: `NetworkTableInstance` (the connection) and
  `StructArrayPublisher` / `StructPublisher`. These send whole objects like `Pose2d` in a format
  AdvantageScope understands directly.
- **25–26:** `Alert` for a disconnected gyro.
- **27–29:** `DriverStation` (is the robot disabled?), `RobotBase` (real or sim?), `TimedRobot`
  (loop period 0.02 s).
- **30–31:** `Field2d` (a field picture with the robot on it) and `SmartDashboard` to show it.
- **32:** `SubsystemBase` — makes `Drive` a command-based subsystem, so commands can require it and
  `periodic()` runs automatically every loop.
- **33:** `ModuleConstants` — for the module configs list.
- **34–35:** Java's `Lock` / `ReentrantLock` — lets two threads take turns safely.
- **37–41:** Javadoc.

### Lines 41–60
- **42:** `Drive extends SubsystemBase`.
- **43–47:** `odometryLock` — `static` so the odometry thread (Phase 8) can use the same lock.
  While the thread writes new samples it holds the lock, and while `Drive` reads them it holds the lock,
  so we never read a half-written sample.
- **49–50:** The gyro IO and its inputs object.
- **51:** The four modules, FL, FR, BL, BR.
- **52–53:** Alert shown if the gyro is disconnected on the real robot.
- **55:** `kinematics` — built from the four module positions on the robot. It knows, for example, that
  turning CCW means the front-left wheel moves toward the back-left.
- **56:** `rawGyroRotation` — our heading: from the gyro when connected, otherwise added up from wheels.
- **57–60:** `lastModulePositions` — the wheel positions from the previous sample, used to compute
  how far each wheel moved since then…

### Lines 61–80
- **61–62:** …starting at zero.
- **63–64:** `poseEstimator` — starts at `(0, 0)`, facing 0°. Every sample we give it the heading and
  the wheel positions, and it updates the pose.
- **66–68:** Logging setup: a `Field2d` and the default NetworkTables instance.
- **69–75:** Three publishers of `SwerveModuleState[]`:
  - `SwerveStates/Measured` — what the wheels are actually doing.
  - `SwerveStates/Setpoints` — what we asked for, before `optimize`.
  - `SwerveStates/SetpointsOptimized` — what we really sent to the modules.
  In AdvantageScope's swerve view you overlay *Measured* on *SetpointsOptimized* to see tracking.
- **76–77:** `Odometry/Robot` — the robot `Pose2d`.
- **78–80:** `SwerveChassisSpeeds/Measured`, and the start of `Gyro/Connected`.

### Lines 81–100
- **81:** `Gyro/Connected` (true/false).
- **82–89:** Four number arrays, one value per module (FL, FR, BL, BR): drive current, steer current,
  drive volts, steer volts. Useful for spotting a stalled or disconnected motor.
- **91–97:** Constructor. It takes the gyro IO and four module IOs, so `RobotContainer` decides
  real vs sim and `Drive` never knows which it got.
- **98:** Remember the gyro IO.
- **99–100:** Put the IOs in an array and loop over them…

### Lines 101–120
- **101:** …wrapping each in a `Module` with its config (`kAllModules[i]`, same FL/FR/BL/BR order).
- **103:** Show the field on SmartDashboard / Glass / AdvantageScope as `"Field"`.
- **104–105:** TODOs for later phases: PathPlanner setup (Phase 7) and starting the odometry thread (Phase 8).
- **108–109:** `periodic()` — runs every 20 ms automatically (because `Drive` is a subsystem).
- **110–116:** **Step 1 — read sensors** inside the lock: gyro first, then each module's `periodic()`
  (which calls its IO's `updateInputs`).
- **118–120:** **Step 2 — disabled.** If the robot is disabled, stop every module…

### Lines 121–140
- **121–124:** …and publish empty setpoint arrays, so AdvantageScope doesn't show old setpoints.
- **127–134:** **Step 3 — odometry.** How many samples this loop? Take the smallest count from all
  modules (and the gyro if it's connected), so we never read past the end of an array.
  In sim this is 1. On the real robot it's about 5 (250 Hz ÷ 50 Hz).
- **135:** Timestamps come from module 0. All signals are sampled together, so they match.
- **137–140:** For each sample `i`, build two arrays for the four modules…

### Lines 141–160
- **141:** `modulePositions[m]` — where wheel `m` was at sample `i`.
- **142–146:** `moduleDeltas[m]` — how far it moved since the last sample (distance now − distance
  before, with the current angle). Then remember this sample as "last".
- **149–150:** **Gyro connected:** the heading is simply the gyro reading for this sample.
- **151–155:** **No gyro (sim, or it unplugged):** `toTwist2d(deltas)` works out how the robot moved
  from the four wheel movements, including how much it **turned** (`dtheta`). We add that to the
  heading. This is why the sim can use an empty `GyroIO`.
- **157:** Give the pose estimator the time, heading and wheel positions for this sample.
- **160:** **Step 4** (comment).

### Lines 161–180
- **161:** Gyro alert, only on the real robot (in sim it's never connected, which is fine).
- **162:** Publish everything (`log()`, at the bottom).
- **165–170:** `runVelocity(speeds)` — speeds are **robot-relative** (forward = the robot's front).
  Field-relative conversion happens in the joystick command, before calling this.
- **171–172:** `discretize` — over one 20 ms loop, driving and turning at the same time traces a curve,
  not a straight line. This corrects for that so the robot doesn't drift sideways while spinning.
- **173:** Kinematics: robot speed → a speed + angle for each of the 4 wheels.
- **174–175:** `desaturateWheelSpeeds` — if any wheel would need more than max speed, scale **all**
  of them down by the same factor. That keeps the direction of motion correct.
- **177:** Log the setpoints before optimizing.
- **178–180:** Send each state to its module. `runSetpoint` optimizes the state **in place**.

### Lines 181–200
- **181:** …so publishing the same array now logs the **optimized** setpoints.
- **184–189:** `runCharacterization(volts)` — all modules straight, fixed voltage (for measuring kS/kV).
- **191–194:** `stop()` — drive at zero speed. Modules keep their angle (kinematics remembers the
  last angle when speed is 0).
- **196–200:** `stopWithX()` — each module's heading becomes the direction from the robot center to
  that wheel…

### Lines 201–220
- **201–203:** …`resetHeadings` stores those angles in the kinematics, then `stop()` sends zero speed
  at those angles. The wheels form an **X**, so the robot is hard to push.
- **206–213:** `getModuleStates()` — measured speed + angle of each module, FL, FR, BL, BR.
- **215–220:** `getModulePositions()` — measured distance + angle of each module…

### Lines 221–240
- **221–222:** …returned as an array.
- **224–227:** `getChassisSpeeds()` — kinematics backwards: the four measured wheel states → robot
  speed. PathPlanner needs this.
- **229–236:** `getWheelRadiusCharacterizationPositions()` — each wheel's position in radians.
- **238–240:** `getFFCharacterizationVelocity()` — start of the average wheel speed…

### Lines 241–260
- **241–245:** …sum of all four ÷ 4, in rad/s.
- **247–250:** `getPose()` — the estimated position on the field.
- **252–255:** `getRotation()` — the heading from that pose. Field-relative driving uses it.
- **257–260:** `setPose(pose)` — "the robot is **here**." Used at the start of auto and to reset the
  heading. It uses `rawGyroRotation` and the current wheel positions, so later updates continue
  smoothly from the new pose.

### Lines 261–280
- **262–266:** `addVisionMeasurement(...)` — just passes a camera pose to the estimator, which blends it
  in based on the standard deviations (how much we trust the camera). Not used until vision is added.
- **268–274:** Max linear and angular speed (from `Constants`). Commands use them to scale joystick
  input.
- **276–277:** `log()` — publishes everything.
- **278–280:** Get the pose once, put it on the `Field2d` and publish it as `Odometry/Robot`.

### Lines 281–301
- **281–283:** Publish measured module states, measured chassis speeds and gyro connected.
- **285–295:** Fill four arrays (one value per module) with currents and volts from each module's
  inputs.
- **296–299:** Publish them.
- **300–301:** End of `log()` and of the class.

---

## DriveCommands.java
`src/main/java/frc/robot/commands/DriveCommands.java`

**Commands that drive the robot from a controller.** It's a "factory" class: you never create a
`DriveCommands`, you call its static methods, which **return** a `Command`. `RobotContainer` uses them
for the default command and the button bindings.

Both commands are **field-relative**: pushing the stick away from you moves the robot away from you,
whichever way the robot is facing. The stick values are -1..1, and `RobotContainer` passes them in
as *suppliers* (functions that read the stick fresh every loop).

### Lines 1–20
- **1–5:** License and package `frc.robot.commands`.
- **7–8:** Static imports: all `DriveConstants` (the heading-lock gains) and `kDeadband`.
- **10–20:** Imports:
  - `MathUtil` — `applyDeadband`.
  - `ProfiledPIDController` + `TrapezoidProfile` — a PID that moves its target smoothly, with limited
    speed and acceleration, instead of jumping.
  - `Rotation2d`, `Translation2d` — angle, and an (x, y) vector.
  - `ChassisSpeeds` — robot speed.
  - `DriverStation`, `Alliance` — which alliance we're on.
  - `Command`, `Commands` — `Commands.run(...)` builds a command from a lambda.
  - `Drive` — the subsystem the commands control.

### Lines 21–40
- **21–22:** `DoubleSupplier` (a function returning a number, e.g. `() -> controller.getLeftY()`) and
  `Supplier<Rotation2d>` (a function returning an angle).
- **24–26:** `final` class with a private constructor: only static methods, never instantiated.
- **28–34:** Javadoc for `joystickDrive`: x is forward, y is left, omega is CCW (the WPILib
  convention). `RobotContainer` flips the controller signs to match.
- **35–39:** `joystickDrive(drive, x, y, omega)` — returns a command.
- **40–41:** `Commands.run(lambda, drive)` — runs the lambda **every loop** until interrupted, and
  `requires` `drive` (so two commands can't drive at once).

### Lines 41–60
- **42–43:** Turn x/y sticks into a direction + amount (helper at line 106).
- **45–47:** Rotation stick: deadband (ignore < 10%), then square it. `copySign` keeps it negative when
  turning the other way (`-0.5² = +0.25`, so we put the minus back). Squaring makes small stick
  movements very gentle and full stick still full speed.
- **49–53:** Scale -1..1 to real speeds: × max m/s for x/y, × max rad/s for rotation. These speeds
  are relative to the **field**.
- **54–55:** `fromFieldRelativeSpeeds(speeds, heading)` rotates them into the **robot's** frame
  (`runVelocity` needs robot-relative). Example: robot facing 90° (left), stick forward → the robot
  must drive to **its own right**. `getDriverHeading` handles the red-alliance flip.
- **56–58:** End of the lambda; `drive` is the required subsystem; end of method.
- **60–63:** Javadoc for `joystickDriveAtAngle`.

### Lines 61–80
- **64–68:** Same as `joystickDrive`, but instead of a rotation stick it takes the **angle to face**.
- **69–75:** The heading controller, with gains and limits from `Constants`
  (`kAngleKp`, `kAngleKd`, max 8 rad/s, max 20 rad/s²). It's created **once** per command, outside
  the lambda, so it remembers its state between loops.
- **76–77:** Continuous input: turning from 170° to −170° goes 20° the short way, not 340°.
- **79–80:** `Commands.run(...)` again.

### Lines 81–100
- **81–83:** Translation from the left stick, same helper.
- **85–87:** `omega` comes from the controller: current heading → target heading. The output is a
  turn speed in rad/s.
- **89–95:** Same as before: build field-relative speeds, convert to robot-relative, drive.
- **96–97:** End of the lambda; requires `drive`.
- **98–99:** `.beforeStarting(...)` runs once when the command starts: reset the controller to the
  **current** heading. Without it, the profile would start from wherever it was the last time the
  button was pressed and the robot would jerk.
- **100:** End of method.

### Lines 101–123
- **102–106:** `getLinearVelocityFromJoysticks(x, y)` — the left stick as one vector.
- **107:** Deadband on the **distance** of the stick from center (`hypot` = √(x²+y²)), not on x and y
  separately. If we deadbanded x and y separately, pushing almost straight forward would snap to
  exactly forward, and diagonals would feel wrong.
- **108:** Cap at 1. A square-gate stick pushed into a corner can read about 1.41.
- **109:** Square the amount (gentle near the center, full at the edge).
- **110–111:** Keep the original direction (`atan2(y, x)`) and return a vector of the new length.
- **114–118:** Javadoc for `getDriverHeading`.
- **119–121:** On blue the field's +X points away from the driver, so use the heading as-is. On red the
  driver stands at the **other** end, so "away from me" is −X: add 180° (`kPi`).
  `getAlliance()` is empty until the Driver Station connects. `.orElse(Alliance.Blue)` then means
  "assume blue", instead of crashing like `.get()` would (a bug in the yotam62 code).
- **122–123:** End of method and class.
