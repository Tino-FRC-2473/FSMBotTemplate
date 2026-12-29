# FSMBotTemplate

This repository is a starting point for a Java WPILib swerve robot. It includes a Phoenix 6
drivetrain, gamepad input, PathPlanner autonomous routines, example mechanisms, and optional
Limelight vision. Robot-specific device IDs and module settings come from Phoenix Tuner X's
generated `TunerConstants.java`.

## How the code is organized

An FSM (finite state machine) represents a system with a current state chosen from a fixed set.
Each system writes outputs for its current state and decides when to transition. For example,
a mechanism might have `IDLE`, `EXTENDING`, and `RETRACTING` states. Autonomous commands can
request a state change; the mechanism continues updating its outputs in the robot loop.

- `src/main/java/frc/robot/Robot.java` connects WPILib lifecycle callbacks to the robot systems.
- `src/main/java/frc/robot/systems/` contains drivetrain, vision, autonomous, and mechanism
  systems. `ExampleFSMSystem.java` is the mechanism example.
- `src/main/java/frc/robot/input/` samples controllers once per teleop loop and provides an
  input snapshot to the systems.
- `src/main/java/frc/robot/subsystems/` contains the Phoenix drivetrain integration.
- `src/main/java/frc/robot/generated/TunerConstants.java` is the robot-specific Phoenix Tuner X
  output.
- `src/main/deploy/pathplanner/` contains the PathPlanner settings, one example path, and one
  example auto.
- `doc/` contains setup, controls, autonomous, mechanism, drivetrain, and vision guides.

Read [`doc/Mechanisms.md`](doc/Mechanisms.md) first for the FSM update and reset contract.

## Build and simulate

Use **Java 25**, as configured by the Gradle build.

```bash
./gradlew build
./gradlew run
```

On Windows, use `gradlew.bat` instead. `run` starts the desktop simulation and Driver Station.
Connect and enable the simulated robot to exercise teleop.

## Robot-specific configuration

Before deploying, verify the CAN IDs, bus, module order, offsets, and motor settings in
`TunerConstants.java`. The PathPlanner mass and moment of inertia are template starting values;
measure or tune them for the robot. The wheel radius in PathPlanner must match the generated
Tuner X configuration. Test new hardware and mechanisms safely at low power.

## Guides

- [`doc/Setup.md`](doc/Setup.md) — Tuner X, CAN IDs, and build/deploy setup.
- [`doc/Controls.md`](doc/Controls.md) — gamepad mapping, ports, and input snapshots.
- [`doc/Autos.md`](doc/Autos.md) — PathPlanner setup, physics values, and autonomous testing.
- [`doc/Mechanisms.md`](doc/Mechanisms.md) — FSM states, reset behavior, commands, and markers.
- [`doc/DrivetrainFSM.md`](doc/DrivetrainFSM.md) — swerve drive state and speed configuration.
- [`doc/Vision.md`](doc/Vision.md) — Limelight configuration and vision validation.
