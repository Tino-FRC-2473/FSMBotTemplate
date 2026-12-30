package frc.robot.input;

import org.littletonrobotics.junction.Logger;

import org.wpilib.driverstation.Gamepad;
import frc.robot.constants.RobotIntegrationConstants;
import frc.robot.input.InputTypes.AxialInput;
import frc.robot.input.InputTypes.ButtonInput;

/** Owns Driver Station gamepads and samples once before any teleop FSM reads the snapshot. */
public final class TeleopInput {
	private final Gamepad driver;
	private final Gamepad mechanism;
	private final Input snapshot = new Input();

	/** Open both gamepads configured in the Driver Station. */
	public TeleopInput() {
		driver = new Gamepad(RobotIntegrationConstants.DRIVER_CONTROLLER_PORT);
		mechanism = new Gamepad(RobotIntegrationConstants.MECHANISM_CONTROLLER_PORT);
		driver.setLeftXDeadband(0.0);
		driver.setLeftYDeadband(0.0);
		driver.setRightXDeadband(0.0);
	}

	/** Synchronize at teleop entry; held buttons must release before becoming active. */
	public Input synchronize() {
		sample(true);
		return snapshot;
	}

	/** Refresh exactly once per teleop iteration, before reading any getters. */
	public Input poll() {
		sample(false);
		return snapshot;
	}

	private void sample(boolean synchronize) {
		boolean driverConnected = driver.isConnected();
		boolean mechanismConnected = mechanism.isConnected();
		snapshot.beginSample(driverConnected, mechanismConnected, synchronize);
		for (AxialInput axis : AxialInput.values()) {
			double value = switch (axis) {
				case DRIVETRAIN_DRIVE_X -> driverConnected ? -driver.getLeftY() : 0.0;
				case DRIVETRAIN_DRIVE_Y -> driverConnected ? -driver.getLeftX() : 0.0;
				case DRIVETRAIN_ROTATE -> driverConnected ? -driver.getRightX() : 0.0;
			};
			snapshot.sampleAxis(axis, value);
		}
		for (ButtonInput button : ButtonInput.values()) {
			boolean connected = switch (button.controller()) {
				case DRIVE -> driverConnected;
				case MECH -> mechanismConnected;
			};
			snapshot.sampleButton(button, connected && readButton(button));
		}
		Logger.recordOutput("Teleop/Input/DriverConnected", driverConnected);
		Logger.recordOutput("Teleop/Input/Forward",
			snapshot.getAxisValue(AxialInput.DRIVETRAIN_DRIVE_X));
		Logger.recordOutput("Teleop/Input/Strafe",
			snapshot.getAxisValue(AxialInput.DRIVETRAIN_DRIVE_Y));
		Logger.recordOutput("Teleop/Input/Rotate",
			snapshot.getAxisValue(AxialInput.DRIVETRAIN_ROTATE));
	}

	private boolean readButton(ButtonInput button) {
		return switch (button) {
			case DRIVETRAIN_RESEED -> driver.getStartButton();
		};
	}
}
