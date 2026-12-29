package frc.robot.motors;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;

import frc.robot.Robot;
import frc.robot.constants.LoggingConstants;

/**
 * The motor manager that facilitates pooling and logging motor outputs.
 */
public class MotorManager {

	/** A global list containing all logged motors, in registration order. */
	private static final List<LoggedMotor> MOTORS = new ArrayList<>();

	/**
	 * Updates all motors in the global list and logs information to Ascope.
	 */
	public static void update() {
		for (LoggedMotor motor : MOTORS) {

			// Update motor simulations
			if (Robot.isSimulation()) {
				motor.updateSimState();
			}

			// Log motor information
			String prefix = LoggingConstants.MOTOR_PREFIX;
			Logger.recordOutput(prefix + motor.getIdentifier()
					+ " Rotations", motor.getLoggedPosition());
			Logger.recordOutput(prefix + motor.getIdentifier()
					+ " Velocity", motor.getLoggedVelocity());
			Logger.recordOutput(prefix + motor.getIdentifier()
					+ " Setpoint", motor.getLoggedSetpoint());
			Logger.recordOutput(prefix + motor.getIdentifier()
					+ " Voltage", motor.getLoggedVoltage());
			Logger.recordOutput(prefix + motor.getIdentifier()
					+ " Current", motor.getLoggedCurrent());
		}
	}

	/**
	 * Adds a motor to the motor list.
	 * @param motor the motor to add
	 */
	public static void addMotor(LoggedMotor motor) {
		MOTORS.add(motor);
	}
}
