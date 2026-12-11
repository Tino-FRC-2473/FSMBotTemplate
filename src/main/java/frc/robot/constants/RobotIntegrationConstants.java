package frc.robot.constants;

/** Driver controls and optional robot integrations. */
public final class RobotIntegrationConstants {
	private RobotIntegrationConstants() { }

	/** Driver Station USB port for the Xbox controller. */
	public static final int DRIVER_CONTROLLER_PORT = 0;
	/** Driver Station USB port for the mechanism Xbox controller. */
	public static final int MECHANISM_CONTROLLER_PORT = 1;
	/** Per-axis normalized stick deadband. */
	public static final double DRIVER_DEADBAND = 0.08;
	/** Fraction of the Phoenix Tuner X measured free speed to allow (1.0 = full speed). */
	public static final double MAX_LINEAR_SPEED_SCALE = 1.0;

	/** Set true only when this robot has a configured Limelight. */
	public static final boolean ENABLE_LIMELIGHT_VISION = true;
	public static final String LIMELIGHT_NAME = "limelight-four";
	public static final int APRILTAG_PIPELINE = 0;
}
