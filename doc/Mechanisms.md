# Mechanisms

## What an FSM is here

An FSM (finite state machine) has a fixed set of states and one current state. Each loop it
writes the output for the current state, then decides the next state. It has no thread of its
own and no default command.

`FSMSystem<S>` is the base class. Your mechanism extends it and supplies its own state enum.
In the example below, `MY_BUTTON` stands for an input that you add to `InputTypes`.

```java
public class ExampleFSMSystem extends FSMSystem<ExampleFSMSystem.FSMState> {
    public enum FSMState { START_STATE, OTHER_STATE }

    @Override
    public void update(Input input) {
        switch (getCurrentState()) {
            case START_STATE -> motor.setThrottle(0);
            case OTHER_STATE -> motor.setThrottle(0.1);
        }
        setCurrentState(nextState(input));
    }

    @Override
    protected FSMState nextState(Input input) {
        if (input == null) {
            return getCurrentState(); // auto: hold the state a command set
        }
        if (input.getButtonValue(ButtonInput.MY_BUTTON)) {
            return FSMState.OTHER_STATE;
        }
        return FSMState.START_STATE;
    }

    @Override
    public void reset() {
        setCurrentState(FSMState.START_STATE);
        update(null); // write the safe output now, not on the next loop
    }
}
```

## `input` can be null

`input` is null during an auto, when the mechanism controller is disconnected, and when
`reset()` calls `update(null)`. A button read on a null `input` throws an exception. Set
`hasInput` once, and check it before every button read:

```java
@Override
protected IntakeFSMState nextState(Input input) {
    // Auto, disabled, or no mechanism controller: there are no buttons to read.
    // Keep the state the auto set. Limit switches still finish a fold.
    boolean hasInput = input != null;

    switch (getCurrentState()) {
        case IDLE_IN_STATE:
            if (hasInput && input.getButtonPressed(ButtonInput.FOLD_OUT_BUTTON)) {
                return IntakeFSMState.FOLD_OUT_STATE;
            }
            if (hasInput && input.getButtonPressed(ButtonInput.PARTIAL_OUT_BUTTON)) {
                return IntakeFSMState.PARTIAL_OUT_STATE;
            }
            return IntakeFSMState.IDLE_IN_STATE;

        case FOLD_OUT_STATE:
            if (isBottomLimitReached()) {
                return IntakeFSMState.IDLE_OUT_STATE;
            }
            if (hasInput && input.getButtonPressed(ButtonInput.FOLD_IN_BUTTON)) {
                return IntakeFSMState.FOLD_IN_STATE;
            }
            return IntakeFSMState.FOLD_OUT_STATE;

        default:
            throw new IllegalStateException("Invalid state: " + getCurrentState());
    }
}
```

Do not return early when `input` is null. Then the limit switch transitions above still run,
and an auto can finish a fold. Put every button read behind `hasInput &&`. The example above
is the team intake; use your own state enum and button names.

The first example on this page returns early on null input. That is safe, but it stops sensor
transitions in auto. Use `hasInput` when a limit switch must finish a move.

## The reset contract

`reset()` must set the safe state **and** write the safe output at once. If it changes only
the enum, the motor keeps its last output until the next update, and a reset can be the last
thing that happens before a mode change.

`Robot` calls `reset()` before an auto, after it, on cancel, on disable, on a mechanism
controller disconnect, and at shutdown. Make it safe to call many times.

## Change state from an auto

`FSMSystem.setStateCommand(state)` returns a one-shot command. It sets the state when the
command starts, then finishes. It does not wait for the mechanism to get there.

Register the commands in `Robot.initializeMechanisms()`, before the auto chooser loads. One
call registers every state; the enum is the list, so a new state needs no new line:

```java
@Override
protected void initializeMechanisms() {
    ExampleFSMSystem example = new ExampleFSMSystem();
    registerMechanism(example);
    NamedStateCommands.register("Example", example, ExampleFSMSystem.FSMState.class);
}
```

The command name is the enum constant name. Then use `Example/START_STATE` and
`Example/OTHER_STATE` as auto steps, or as **event markers** on a path. An event marker
changes the state while the robot drives. Name each state as the action you want to see in
the PathPlanner list.

Two limits:

- The command finishes at once. If the action needs time, add a wait step or a later marker.

To check this path, use `TestFSMSystem`. It has five states and no motor.
`Robot.initializeMechanisms()` registers it and `Test/TEST_STATE_1` to
`Test/TEST_STATE_5` before the autos load. Add those names to an auto, then watch
`TestFSM/State` in AdvantageScope.

Mechanism implementations use the protected `setCurrentState(state)` helper for internal
transitions. Use `setStateCommand(state)` when another system needs to request a state change.

If a registered mechanism throws a runtime exception while updating, the robot resets the
registered mechanisms and latches them off until robot code restarts. This intentionally
favors stopping safely over allowing unaffected mechanisms to continue through the match.

## Copy the example

`src/main/java/frc/robot/systems/ExampleFSMSystem.java` is a full example. It compiles with
the robot code, but nothing creates it until you register it. Copy the file into the same
folder, rename the class and the state enum, change the state handlers, and replace the motor
with your hardware. Put your device IDs in `HardwareMap`. Do not change the example file
itself.

## Tested status

The state command path is tested on the robot with `TestFSMSystem`. Those runs used the old
`Test/State1` to `Test/State5` names, and `TestFSM/State` changed while the path ran. The
enum-derived names (`Test/TEST_STATE_1` to `Test/TEST_STATE_5`) and `NamedStateCommands` have
not run on the robot yet. A real mechanism with a motor and limit switches has not run an
auto yet. Test your own mechanism at low power first.
