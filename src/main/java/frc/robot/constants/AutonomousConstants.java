package frc.robot.constants;

/** Initial PathPlanner feedback gains; tune at low speed on the actual robot. */
public final class AutonomousConstants {
	private AutonomousConstants() { }

	public static final double TRANSLATION_KP = 5.0;
	public static final double ROTATION_KP = 5.0;
	public static final double TIMEOUT_SECONDS = 15.0;
}
