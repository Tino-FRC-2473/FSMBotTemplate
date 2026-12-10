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
            case START_STATE -> motor.set(0);
            case OTHER_STATE -> motor.set(0.1);
        }
        setCurrentState(nextState(input));
    }

    @Override
    protected FSMState nextState(Input input) {
        if (input != null && input.getButtonValue(ButtonInput.MY_BUTTON)) {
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

## The reset contract

`reset()` must set the safe state **and** write the safe output at once. If it changes only
the enum, the motor keeps its last output until the next update, and a reset can be the last
thing that happens before a mode change.

`Robot` calls `reset()` before an auto, after it, on cancel, on disable, on a mechanism
controller disconnect, and at shutdown. Make it safe to call many times.

## Change state from an auto

`FSMSystem.setStateCommand(state)` returns a one-shot command. It sets the state when the
command starts, then finishes. It does not wait for the mechanism to get there.

Register the command in `Robot.initializeMechanisms()`, before the auto chooser loads:

```java
@Override
protected void initializeMechanisms() {
    ExampleFSMSystem example = new ExampleFSMSystem();
    registerMechanism(example);
    NamedCommands.registerCommand("Example/Run",
        example.setStateCommand(ExampleFSMSystem.FSMState.OTHER_STATE));
    NamedCommands.registerCommand("Example/Stop",
        example.setStateCommand(ExampleFSMSystem.FSMState.START_STATE));
}
```

Then use `Example/Run` and `Example/Stop` as auto steps, or as **event markers** on a path.
An event marker changes the state while the robot drives.

Two limits:

- The command finishes at once. If the action needs time, add a wait step or a later marker.
- A second setter can replace the state before the mechanism writes its output. Do not stack
  setters in the same tick.

`setState(state)` does the same thing from Java code.

## Copy the example

`doc/examples/ExampleFSMSystem.java` is a full example. It sits outside `src/main/java`, so it
is not compiled, not deployed, and not checked by checkstyle. Copy it into
`src/main/java/frc/robot/systems/`, rename the class and the state enum, and replace the motor
with real hardware.

## Tested status

The state command path is proven in **simulation** only: a test path with an event marker sets
a mechanism state while the path runs. No mechanism has run an auto on the real robot yet.
Test it with one mechanism at low power first.
