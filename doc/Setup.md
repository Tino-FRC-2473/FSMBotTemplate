# Setup

## 1. Get the Tuner X file

`src/main/java/frc/robot/generated/TunerConstants.java` comes from the **2026 Phoenix Tuner X
Swerve Project Generator**. To use another robot, replace the whole file with that robot's
output.

The generated file must:

- stay in the `frc.robot.generated` package;
- keep its `createDrivetrain()` factory;
- import this template's `frc.robot.subsystems.CommandSwerveDrivetrain`.

Do not copy Tuner X's own `CommandSwerveDrivetrain` wrapper over the template one. Do not
edit the generated file by hand, apart from the three team edits below.

## 2. The three team edits

This copy of the file has three edits that the generator does not make:

1. `kWheelRadius` is `Inches.of(2.0)`, not the generated `1.875`. 2.0 in = 50.8 mm. It must
   match `driveWheelRadius` in `src/main/deploy/pathplanner/settings.json`, which is
   `0.0508` m.
2. The drive inversion block has a note: the signs are verified on the robot, left not
   inverted and right inverted.
3. `kCANBus` is `new CANBus("Drivetrain")` with no second argument. Do not add a hoot file
   path: that argument loads a file for replay, and the robot has no such file.

When you replace the file, make these three edits again. Then check the signs on the robot.

## 3. CAN IDs

The drivetrain CAN IDs, encoder offsets, module positions, and gains all live in
`TunerConstants`. The dev-bot IDs count modules counterclockwise from back-right:
1 = back-right, 2 = front-right, 3 = front-left, and 4 = back-left. The second digit
identifies the device: 0 = CANcoder, 1 = drive motor, and 2 = steer motor. The Pigeon is
CAN ID 33 per the wiring chart. Do not copy drivetrain IDs into the `constants` package.

Add your mechanism IDs to `frc.robot.HardwareMap` and read them from there. The template
keeps one example line for you to copy.

## 4. Build

Use **Java 25**, as required by this WPILib 2027 beta project.

```bash
./gradlew test build
./gradlew checkstyleMain
```

Checkstyle prints warnings only: the build does not fail on them.

## 5. Logging is on

`Robot` calls `configureLogging()`, which starts AdvantageKit with an NT4 publisher. Logging
crashed robot code once on an earlier build, so test it on your robot before you rely on it.
View the values in AdvantageScope.

## 6. Phoenix signal logging is off

`Robot.robotInit()` calls `SignalLogger.enableAutoLogging(false)`. Phoenix writes hoot files
by default, and that logging can cause loop overruns. Nothing in this template reads hoot
files. Remove the call only if you need signal logs.

## 7. Controllers

Assign the driver and mechanism gamepads to Driver Station USB ports 0 and 1. WPILib's
`Gamepad` reads the control mapping configured in the Driver Station. Change the ports in
`frc.robot.constants.RobotIntegrationConstants`.
