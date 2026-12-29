package frc.robot.systems;

import java.util.Objects;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import frc.robot.input.Input;

/**
 * Manually updated state machine shared by teleop and autonomous.
 * Implementing Subsystem supplies command requirements, not an automatic update loop.
 * Each implementation controls its update order so it can apply outputs and process
 * sensors before choosing the next state.
 * @param <S> the mechanism's state type
 */
public abstract class FSMSystem<S> implements Subsystem {
	private S currentState;

	/**
	 * Return the current state.
	 * @return the state most recently assigned
	 */
	public S getCurrentState() {
		return currentState;
	}

	/** Assign the next state from this system or a state-setting command. */
	protected void setCurrentState(S newState) {
		currentState = Objects.requireNonNull(newState, "state");
	}

	/**
	 * Create a command that sets state once on initialization and finishes immediately.
	 * It requires this FSM, but does not tick it, hold its state, or wait for physical completion.
	 * @param state state to assign when the command runs
	 * @return a reusable one-shot command suitable for PathPlanner NamedCommands
	 */
	public Command setStateCommand(S state) {
		Objects.requireNonNull(state, "state");
		return Commands.runOnce(() -> setCurrentState(state), this);
	}

	/**
	 * Immediately restore safe state AND safe outputs, even when no update follows.
	 * Called before autonomous and on completion, cancellation, disable, and mode changes.
	 */
	public abstract void reset();

	/**
	 * Apply state outputs and advance normal transitions once per enabled loop.
	 * Null input means no controller input, not "stop": sensor/timer transitions still run.
	 * @param input teleop controller input, or null during autonomous
	 */
	public abstract void update(Input input);

	/**
	 * Read-only transition decision. Controller-driven changes must check for non-null input;
	 * sensor/timer-driven changes can operate in either mode.
	 * @param input teleop controller input, or null during autonomous
	 * @return state for the next update
	 */
	protected abstract S nextState(Input input);
}
