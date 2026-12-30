# Controls

## Gamepad map

| Controller | Control | Action |
| --- | --- | --- |
| Driver gamepad | Left stick Y | Forward and backward |
| Driver gamepad | Left stick X | Strafe left and right |
| Driver gamepad | Right stick X | Rotate counterclockwise and clockwise |
| Driver gamepad | Start | Reset field-centric forward |

To reset forward, point the robot toward the direction you want as "forward", then press
Start. Start resets the field heading only. It does not reset the pose from vision.

Stick response is linear. Each axis gets its own deadband.

## Ports and settings

WPILib's `Gamepad` uses the logical controls mapped by the Driver Station. Assign the driver
and mechanism gamepads to the configured USB ports there.

All of these are in `frc.robot.constants.RobotIntegrationConstants`:

| Name | Default | Meaning |
| --- | --- | --- |
| `DRIVER_CONTROLLER_PORT` | `0` | Driver gamepad port |
| `MECHANISM_CONTROLLER_PORT` | `1` | Mechanism gamepad port |
| `DRIVER_DEADBAND` | `0.08` | Per-axis stick deadband, normalized |
| `MAX_LINEAR_SPEED_SCALE` | `1.0` | Fraction of the Tuner X free speed to allow |

The deadband is applied in one place: `DrivetrainFSMSystem.update()`. `TeleopInput` only
normalizes the raw stick values to `[-1, 1]`.

`MAX_LINEAR_SPEED_SCALE` limits **teleop only**. It does not slow PathPlanner autos. Use the
path velocity limits for that.

## Input API

`TeleopInput` owns the two gamepads. Each FSM reads the read-only `Input` snapshot:

```java
public void update(Input input) {
    // input is null in autonomous and when the controller is disconnected.
    if (input != null && input.getButtonPressed(ButtonInput.MY_BUTTON)) {
        setCurrentState(MyState.RUNNING);
    }
    // Always write the output for the current state, even when input is null.
}
```

`Robot` calls `input.poll()` once per teleop loop. Do not read a controller inside an FSM.

- `getButtonValue` — held now.
- `getButtonPressed` — went down since the last sample.
- `getButtonReleased` — went up since the last sample.

The getters do not use up the edge.

To add an action, edit two places: the enum in `InputTypes`, and the physical binding in
`TeleopInput`.

## Simulation input check

The WPILib simulation GUI's keyboard joystick must be assigned to driver port `0`. During
teleop, AdvantageScope should show `Teleop/Input/DriverConnected` as `true`; pressing a
mapped drive key should change `Teleop/Input/Forward`, `Strafe`, or `Rotate`. Those values
should then produce nonzero `Drivetrain/Chassis/CommandedVx_mps`,
`CommandedVy_mps`, or `CommandedOmega_radps`.

## Controller disconnects

- **Driver disconnect**: the drivetrain commands zero. Drive works again after the
  controller reconnects and the stick moves.
- **Mechanism disconnect**: `Robot` resets each registered mechanism, then keeps ticking
  them with `null` input. Sensor and timer transitions keep running from the safe state.
- A button you hold during a reconnect stays blocked until you release it.

## No trigger threshold

This template has no trigger binding, so the old `TRIGGER_THRESHOLD` constant is gone. If
you add a trigger-backed button, compare the trigger axis with your own threshold in
`TeleopInput`.
