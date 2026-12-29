# Autos

Autos use PathPlannerLib and come from the PathPlanner GUI. The template ships `Example Auto`,
which follows `Example Path`. PathPlannerLib's 2027 `AutoBuilder.buildAutoChooser()` API
provides the selectable GUI auto list published to the dashboard.

## Tested on the robot

Autos have run on the robot with `TestFSMSystem`: named commands changed `TestFSM/State` while
the path ran. Those runs used the old `Test/State1` to `Test/State5` names. The enum-derived
names (`Test/TEST_STATE_1` to `Test/TEST_STATE_5`) and `NamedStateCommands` have not run on
the robot yet. Autos have also run with AprilTags in view during the path. Watch
`TestFSM/State` in AdvantageScope.

## Physics values are starting points

`src/main/deploy/pathplanner/settings.json` holds the robot physics that PathPlanner uses to
plan speeds:

| Value | Template value | Status |
| --- | --- | --- |
| `robotMass` | `28.0` kg | Template default, not measured |
| `robotMOI` | `3.4` | Template default, not measured |
| `driveWheelRadius` | `0.0508` m (2.0 in) | Must match `TunerConstants` |
| `maxDriveSpeed` | `5.23` m/s | Matches `kSpeedAt12Volts` |
| Module positions | `±0.282575` m | Matches the generated geometry |

Measure the mass and the moment of inertia of your robot, then enter them in the GUI. Wrong
values make the paths drive too slow, too fast, or with too little acceleration.

`PathPlannerAutoSystem` checks the module positions at startup. If they differ from
`TunerConstants` by more than 1 mm, autos do not start and teleop still works.

## Wheel radius

The wheel radius must be 2.0 in in both places:

- `TunerConstants.kWheelRadius` — `Inches.of(2.0)`
- PathPlanner `driveWheelRadius` — `0.0508` m

If these two disagree, the robot drives a different distance than the path expects.

## Module order

Enter the module positions in the GUI in this order: front-left, front-right, back-left,
back-right.

## Run an auto

1. Open the project in the 2027 PathPlanner GUI.
2. Pick the routine in the dashboard **Auto Chooser**.
3. Check that **Auto/Ready** is true.
4. Put the robot at the starting pose of the routine.
5. Enable autonomous.

The template cancels the auto and stops the drivetrain when:

- the routine finishes;
- you disable the robot or change mode;
- **15 seconds** pass (`AutonomousConstants.TIMEOUT_SECONDS`).

**Red and blue**: PathPlanner flips the paths for the red alliance. An unknown alliance is
treated as blue, so check the Driver Station alliance before you enable.

## Add an auto

1. In the GUI, make a path under `paths/` and an auto under `autos/`.
2. Turn on **Reset Odometry** in the auto, so PathPlanner sets the starting pose.
3. Keep the last path end velocity at zero for the first test.
4. Start with low path limits, for example 0.5 m/s and 0.5 m/s².
5. Tune `AutonomousConstants.TRANSLATION_KP` and `ROTATION_KP` on the robot.

To change a mechanism state during a path, add an event marker with a registered named
command. See [`Mechanisms.md`](Mechanisms.md).
