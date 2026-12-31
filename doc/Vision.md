# Vision system

`VisionSystem` reads one Limelight and adds AprilTag poses to the drivetrain pose
estimator. It is not a shared mechanism: `Robot` ticks it once per loop in every mode, and
a vision error never stops the drive.

Vision is **on** in this template. `RobotIntegrationConstants.ENABLE_LIMELIGHT_VISION` is
`true`, the camera name is `limelight-four`, and the AprilTag pipeline is `0`.

## Tested status

| Case | Status |
| --- | --- |
| Vision alone, tags in view | Works on the robot |
| Drive and autos with no tags in view | Works on the robot |
| **Tags in view while an auto runs** | Works on the robot |

All three cases are tested on the robot. If you change the camera mount or the field, check
`Vision/Accepted` and `Vision/Camera/HasTarget` again.

## Reported status

The status is a **report**, not a goal or a state machine. It is derived from the last rejection
reason and is logged for diagnostics.

| State | Meaning |
| --- | --- |
| `WAITING_FOR_TAGS` | The camera sees no tag |
| `TRACKING` | The last frame was accepted |
| `REJECTING_ESTIMATE` | A tag is visible, but the frame was rejected |

`getLastRejectionReason()` gives the detail. `NO_TAGS` maps to `WAITING_FOR_TAGS`, `NONE`
maps to `TRACKING`, and every other reason maps to `REJECTING_ESTIMATE`.

## Camera settings written at startup

The constructor sets these once:

| Call | Value | Why |
| --- | --- | --- |
| `setPipelineIndex` | `APRILTAG_PIPELINE` (`0`) | Use the AprilTag pipeline |
| `setLEDMode_PipelineControl` | — | The pipeline turns the LEDs on and off |
| `SetIMUMode` | `3` | Take the robot heading from the drivetrain, so the camera and the gyro agree |
| `SetIMUAssistAlpha` | `0.01` | Small correction only; the drivetrain heading wins |

`configureCameraPose` is `false` by default, so you set the camera-to-robot transform in the
Limelight web UI. If you set it to `true`, `robotToCamera` is sent to the camera at startup.

## MegaTag1 and MegaTag2

Each frame is read twice:

- `getBotPoseEstimate_wpiBlue_MegaTag2` — MegaTag2. It solves its position with the heading
  that we send it, so its own heading holds no new information.
- `getBotPoseEstimate_wpiBlue` — MegaTag1, solved from tag geometry alone. This is the only
  source that can correct yaw.

The vision system takes the position from MegaTag2 and the rotation from MegaTag1 **when the MegaTag1
frame passes the same checks**. If it does not, the FSM keeps the gyro heading and tells the
estimator to ignore vision yaw. The heading is then corrected over several frames, not in one
jump.

MegaTag1 heading depends on the camera mounting transform. A wrong transform shows up as a
constant heading error that vision cannot remove.

## Quality checks

A frame is accepted only if all of these hold:

| Check | Default | Constant |
| --- | --- | --- |
| Fresh | no more than 0.50 s old | `MAX_MEASUREMENT_AGE_SECONDS` |
| Not from the future | no more than 0.05 s ahead | `MAX_FUTURE_TIMESTAMP_SECONDS` |
| Unambiguous | one tag at 0.20 or less | `MAX_TAG_AMBIGUITY` |
| Close enough | average 6.0 m or less | `MAX_AVERAGE_TAG_DISTANCE_METERS` |
| New | timestamp greater than the last one | — |

A frame that fails still uses up its timestamp, so the same frame is never tried twice. The
values are in `VisionConstants` and in `VisionSystem.Config`.

## First fix and seeding

The estimator starts at the boot pose. Adding vision as a correction alone would still show
`0,0` after a pose reset. So the first frame that passes the checks **replaces** the pose with
`seedPoseFromVision`. One tag counts only when it is no farther than
`MAX_SEED_TAG_DISTANCE_METERS` (3.0 m); two or more tags always count.

After that, frames go through `addVisionMeasurement`.

## If vision fails

`Robot.updateVisionSafely()` catches read errors. One error is retried on the next loop.
Vision is turned off only after `MAX_CONSECUTIVE_READ_FAILURES` errors in a row (about 0.5 s
at 50 Hz). Drive and autos keep working without vision.

## Update rate

Camera reads run every loop (50 Hz). The `Vision/*` log values write every second loop
(25 Hz), together with the camera status keys, so the log does not hold the loop.

## Dashboard keys

`Vision/State`, `Vision/Accepted`, `Vision/RejectionReason`, `Vision/Localized`,
`Vision/SeedCount`, `Vision/HeadingFromTags`, `Vision/Camera/HasTarget`.

If `Vision/Camera/HasTarget` stays false with a tag in view, check `LIMELIGHT_NAME`, the
network, and the pipeline number.
