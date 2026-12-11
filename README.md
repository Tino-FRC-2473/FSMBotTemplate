# FSMBotTemplate

A Java 17 WPILib template for a swerve robot. You can read this code and these docs without
help from an AI.

## What is in the template

- **Drivetrain**: Phoenix swerve with field-centric drive, written as a finite state machine
  (FSM).
- **Teleop**: two Xbox controllers, one for the driver and one for mechanisms.
- **Autonomous**: PathPlanner routines from the GUI. `Example Auto` follows `Example Path`.
- **Mechanisms**: `FSMSystem`, a small state machine base class. Autos change states with
  commands.
- **Vision**: Limelight with AprilTags. It is on and uses the camera `limelight-four`.

## What works today

| Part | Status |
| --- | --- |
| Drive with the Xbox controller | Works on the robot |
| Drive inversion signs | Verified on the robot |
| Vision by itself, with tags in view | Works on the robot |
| Autos with no tags in view | Works on the robot |
| Vision with tags in view **during an auto** | Works on the robot |
| A mechanism auto with `TestFSMSystem` | Works on the robot |
| A mechanism auto with a real mechanism | **Not tested yet** |

Test your own mechanism at low power before you trust it in an auto.

## Defaults you must change

The PathPlanner physics values are starting points, not measurements:

- Robot mass `28.0` kg and moment of inertia `3.4` are template defaults. Measure or tune
  them for your robot.
- The wheel radius must be 2.0 in (50.8 mm), in `TunerConstants` and in
  `pathplanner/settings.json`.

## Build

Use **Java 17**.

```bash
./gradlew build
```

Simulation: `./gradlew simulateJava`.

## Read next

- [`doc/Setup.md`](doc/Setup.md) — the Tuner X file, CAN IDs, build commands.
- [`doc/Controls.md`](doc/Controls.md) — the Xbox map and the input API.
- [`doc/Autos.md`](doc/Autos.md) — PathPlanner setup and the physics defaults.
- [`doc/Mechanisms.md`](doc/Mechanisms.md) — FSM states, commands, event markers.
- [`doc/DrivetrainFSM.md`](doc/DrivetrainFSM.md) — how the drive states work.
- [`doc/VisionFSM.md`](doc/VisionFSM.md) — Limelight settings and the test status.

The old design spec is in [`doc/archive/`](doc/archive/xbox-swerve-template-spec.md). It is
history, not a guide.
