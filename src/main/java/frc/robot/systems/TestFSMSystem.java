package frc.robot.systems;

// WPILib Imports


// Third party Imports
import org.littletonrobotics.junction.Logger;

// Robot Imports
import frc.robot.constants.LoggingConstants;
import frc.robot.input.Input;

/**
 * Test mechanism with five states and no hardware.
 * Use it to verify mechanism registration and state logging. The current state is recorded
 * to the AdvantageKit log under "TestFSM/State".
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
		setCurrentState(FSMState.TEST_STATE_1);
	}

	@Override
	public void update(Input input) {
		setCurrentState(nextState(input));
	}

	@Override
	protected void setCurrentState(FSMState state) {
		super.setCurrentState(state);
		showState();
	}

	/* ======================== Protected methods ======================== */

	@Override
	protected FSMState nextState(Input input) {
		// Teleop and sensor input do not change this test state.
		return getCurrentState();
	}

	/* ======================== Private methods ======================== */

	private void showState() {
		Logger.recordOutput(LoggingConstants.TEST_FSM_STATE, getCurrentState().name());
	}
}
