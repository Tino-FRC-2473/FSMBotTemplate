package frc.robot.constants;

/** Shared AdvantageKit output keys and prefixes. */
public final class LoggingConstants {
	private LoggingConstants() { }

	/** Prefix for the additional telemetry recorded for wrapped motors. */
	public static final String MOTOR_PREFIX = "Motor ";
	/** State key for the teleoperated swerve state machine. */
	public static final String DRIVETRAIN_FSM_STATE = "Drivetrain/FSMState";
	/** State key for the example test mechanism. */
	public static final String TEST_FSM_STATE = "TestFSM/State";
}
