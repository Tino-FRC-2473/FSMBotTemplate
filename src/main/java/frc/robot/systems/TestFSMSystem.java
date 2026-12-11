package frc.robot.systems;

// WPILib Imports


// Third party Imports
import org.littletonrobotics.junction.Logger;

// Robot Imports
import frc.robot.input.Input;

/**
 * Test mechanism with five states and no hardware.
 * Use it to check that an auto changes mechanism states. Robot.initializeMechanisms()
 * registers it and one named command for each state. The current state shows on
 * SmartDashboard under "TestFSM/State" and is recorded to the AdvantageKit log.
 */
public class TestFSMSystem extends FSMSystem<TestFSMSystem.FSMState> {
	/** Five test states. */
	public enum FSMState {
		TEST_STATE_1,
		TEST_STATE_2,
		TEST_STATE_3,
		TEST_STATE_4,
		TEST_STATE_5
	}

	/* ======================== Constants ======================== */

	private static final String STATE_KEY = "TestFSM/State";

	/* ======================== Constructor ======================== */
	/**
	 * Create the test system in its first state.
	 */
	public TestFSMSystem() {
		reset();
	}

	/* ======================== Public methods ======================== */

	@Override
	public void reset() {
		setState(FSMState.TEST_STATE_1);
	}

	@Override
	public void update(Input input) {
		setCurrentState(nextState(input));
	}

	@Override
	public void setState(FSMState state) {
		super.setState(state);
		showState();
	}

	/* ======================== Protected methods ======================== */

	@Override
	protected FSMState nextState(Input input) {
		// Autos set the state with a command, and the state must stay until the next
		// command. Teleop and sensor input do not change it.
		return getCurrentState();
	}

	/* ======================== Private methods ======================== */

	private void showState() {
		Logger.recordOutput(STATE_KEY, getCurrentState().name());
	}
}
