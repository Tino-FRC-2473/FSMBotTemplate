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
edit the generated file by hand, apart from the two team edits below.

## 2. The two team edits

This copy of the file has two edits that the generator does not make:

1. `kWheelRadius` is `Inches.of(2.0)`, not the generated `1.875`. 2.0 in = 50.8 mm. It must
   match `driveWheelRadius` in `src/main/deploy/pathplanner/settings.json`, which is
   `0.0508` m.
2. The drive inversion block has a note: the signs are verified on the robot, left not
   inverted and right inverted.

When you replace the file, make these two edits again. Then check the signs on the robot.

## 3. CAN IDs

The drivetrain CAN IDs, encoder offsets, module positions, and gains all live in
`TunerConstants`. Do not copy them into `Constants.java`.

Add your mechanism IDs to `frc.robot.HardwareMap` and read them from there. The template
keeps one example line for you to copy.

## 4. Build

Use **Java 17**. Gradle 8.11 does not run on newer Java versions.

```bash
./gradlew test build
./gradlew checkstyleMain
```

Checkstyle prints warnings only: the build does not fail on them.

## 5. Logging is off

`Robot` has `//configureLogging();` commented out. Logging crashed robot code once, so it
stays off until someone tests it on that robot. Leave the line as it is unless you plan to
test it.

## 6. Controllers

Driver Xbox: Driver Station USB port 0. Mechanism Xbox: port 1. Change the ports in
`Constants.RobotIntegration`.
