package frc.robot.motors;

import org.wpilib.math.system.DCMotor;

/**
 * Holds constants for the motor IO class such as default motor info.
 */
public class MotorConstants {
	public static final String LOGGING_PREFIX = "Motor ";
	public static final DCMotor DEFAULT_SPARK_CONFIG = DCMotor.getNeo550(1);
	public static final DCMotor DEFAULT_TALONFX_CONFIG = DCMotor.getKrakenX60(1);
}
