package frc.robot.systems;

// WPILib Imports

// Third party Hardware Imports
import com.revrobotics.spark.SparkMax;

// Robot Imports
import frc.robot.HardwareMap;
import frc.robot.input.Input;
import org.wpilib.hardware.bus.CANPort;
import frc.robot.motors.SparkMaxWrapper;

/**
 * Example mechanism with one motor and two states.
 * Duplicate this file, rename the class and its state enum, and write the code for your
 * mechanism in the copy. Keep this file unchanged so the example stays correct.
 */
public class ExampleFSMSystem extends FSMSystem<ExampleFSMSystem.FSMState> {
	/** States for the example mechanism. */
	public enum FSMState {
		START_STATE,
		OTHER_STATE
	}

	/* ======================== Constants ======================== */

	private static final float MOTOR_RUN_POWER = 0.1f;

	/* ======================== Private variables ======================== */

	// Hardware devices should be owned by one and only one system. They must
	// be private to their owner system and may not be used elsewhere.
	private SparkMax exampleMotor;

	/* ======================== Constructor ======================== */
	/**
	 * Create FSMSystem and initialize to starting state. Also perform any
	 * one-time initialization or configuration of hardware required. Note
	 * the constructor is called only once when the robot boots.
	 */
	public ExampleFSMSystem() {
		// Perform hardware init using a wrapper class
		// this is so we can see motor outputs during simulation
		exampleMotor = new SparkMaxWrapper(
			CANPort.CAN_S0,
			HardwareMap.CAN_ID_EXAMPLE_MOTOR,
			SparkMax.MotorType.kBrushless);

		// Reset state machine
		reset();
	}

	/* ======================== Public methods ======================== */

	// overridden methods don't require javadocs
	// however, you may want to add implementation specific javadocs

	@Override
	public void reset() {
		setCurrentState(FSMState.START_STATE);

		// Call one tick of update to ensure outputs reflect start state
		update(null);
	}

	@Override
	public void update(Input input) {
		switch (getCurrentState()) {
			case START_STATE:
				handleStartState(input);
				break;

			case OTHER_STATE:
				handleOtherState(input);
				break;

			default:
				throw new IllegalStateException("Invalid state: " + getCurrentState().toString());
		}
		setCurrentState(nextState(input));
	}

	/* ======================== Protected methods ======================== */

	@Override
	protected FSMState nextState(Input input) {
		// In auto there is no controller input. Keep the state that the auto set with a
		// command, so it runs until another command changes it. Put sensor or timer
		// transitions above this line if the mechanism needs them in auto.
		if (input == null) {
			return getCurrentState();
		}

		switch (getCurrentState()) {
			case START_STATE:
				// Example only: any controller input moves to OTHER_STATE.
				// Use a button from frc.robot.input.InputTypes in your own system.
				return FSMState.OTHER_STATE;

			case OTHER_STATE:
				return FSMState.OTHER_STATE;

			default:
				throw new IllegalStateException("Invalid state: " + getCurrentState().toString());
		}
	}

	/* ------------------------ FSM state handlers ------------------------ */
	/**
	 * Handle behavior in START_STATE.
	 * @param input Global Input if robot in teleop mode or null if
	 *        the robot is in autonomous mode.
	 */
	private void handleStartState(Input input) {
		exampleMotor.setThrottle(0);
	}
	/**
	 * Handle behavior in OTHER_STATE.
	 * @param input Global Input if robot in teleop mode or null if
	 *        the robot is in autonomous mode.
	 */
	private void handleOtherState(Input input) {
		exampleMotor.setThrottle(MOTOR_RUN_POWER);
	}

}
