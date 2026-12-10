package frc.robot.input;

import static frc.robot.input.InputTypes.ControllerType.DRIVE;

/** Logical teleop actions; their physical bindings belong only to TeleopInput. */
public final class InputTypes {
	private InputTypes() { }

	/** Which Xbox controller owns an input. */
	public enum ControllerType {
		DRIVE,
		MECH
	}
	public interface InputType {
		/**
		 * @return Enum constant representing which controller this input is from.
		 */
		ControllerType controller();
	}

	public enum AxialInput implements InputType {
		/** Positive forward, normalized [-1, 1]. */
		DRIVETRAIN_DRIVE_X(DRIVE),
		/** Positive left, normalized [-1, 1]. */
		DRIVETRAIN_DRIVE_Y(DRIVE),
		/** Positive counterclockwise, normalized [-1, 1]. */
		DRIVETRAIN_ROTATE(DRIVE);

		private ControllerType controllerType;
		AxialInput(ControllerType controller) {
			controllerType = controller;
		}

		@Override
		public ControllerType controller() {
			return controllerType;
		}
	}

	public enum ButtonInput implements InputType {
		DRIVETRAIN_RESEED(DRIVE);

		private ControllerType controllerType;
		ButtonInput(ControllerType controller) {
			controllerType = controller;
		}

		@Override
		public ControllerType controller() {
			return controllerType;
		}
	}
}
