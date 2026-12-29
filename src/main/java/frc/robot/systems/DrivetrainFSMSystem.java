package frc.robot.systems;

import java.util.Objects;
import java.util.function.Function;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.util.MathUtil;
import frc.robot.constants.LoggingConstants;
import frc.robot.input.Input;
import frc.robot.input.InputTypes.AxialInput;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Generic manually ticked field-centric swerve FSM. Driver axes are normalized in the input
 * abstraction; per-axis deadband, speed scaling, and all stop behavior are handled here.
 */
public class DrivetrainFSMSystem extends FSMSystem<DrivetrainFSMSystem.DriveState> {
	/** Drive output state reported once per tick. */
	public enum DriveState {
		/** No usable controller or every axis inside the deadband; zero demand is commanded. */
		STOPPED,
		/** A nonzero chassis demand is being commanded. */
		DRIVING
	}

	/**
	 * Normalized chassis demand, with each component expected in the range [-1, 1].
	 * @param forward positive forward
	 * @param left positive left
	 * @param rotation positive counterclockwise
	 */
	public record DriveInput(double forward, double left, double rotation) { }

	/**
	 * Validated robot-provided drive limits and input deadband.
	 * @param maxLinearSpeedMetersPerSecond scaled chassis speed limit
	 * @param maxAngularSpeedRadiansPerSecond derived chassis rotation limit
	 * @param deadband per-axis normalized stick deadband
	 */
	public record Config(
		double maxLinearSpeedMetersPerSecond,
		double maxAngularSpeedRadiansPerSecond,
		double deadband) {
		/** Reject nonpositive or nonfinite limits and a deadband outside [0, 1). */
		public Config {
			if (!Double.isFinite(maxLinearSpeedMetersPerSecond)
				|| maxLinearSpeedMetersPerSecond <= 0.0) {
				throw new IllegalArgumentException(
					"Maximum linear speed must be finite and positive");
			}
			if (!Double.isFinite(maxAngularSpeedRadiansPerSecond)
				|| maxAngularSpeedRadiansPerSecond <= 0.0) {
				throw new IllegalArgumentException(
					"Maximum angular speed must be finite and positive");
			}
			if (!Double.isFinite(deadband) || deadband < 0.0 || deadband >= 1.0) {
				throw new IllegalArgumentException("Deadband must be in the range [0, 1)");
			}
		}
	}

	private final CommandSwerveDrivetrain drivetrain;
	private final Config config;
	private final Function<Input, DriveInput> inputMapper;
	private DriveState lastLoggedState;

	/**
	 * Create the drive FSM and immediately command a safe stopped state.
	 * @param drivetrainSubsystem drivetrain that owns the module outputs
	 * @param driveConfig validated speed limits and deadband
	 * @param demandMapper converts the teleop snapshot to normalized chassis demand
	 */
	public DrivetrainFSMSystem(
		CommandSwerveDrivetrain drivetrainSubsystem,
		Config driveConfig,
		Function<Input, DriveInput> demandMapper) {
		this.drivetrain = Objects.requireNonNull(drivetrainSubsystem, "drivetrain");
		this.config = Objects.requireNonNull(driveConfig, "config");
		this.inputMapper = Objects.requireNonNull(demandMapper, "inputMapper");
		reset();
	}

	/**
	 * Change the state AND stop the wheels at once. Changing only the enum would leave the
	 * last commanded velocity running until the next update, and a reset can be the last
	 * thing that happens before a mode change.
	 */
	@Override
	public void reset() {
		setCurrentState(DriveState.STOPPED);
		drivetrain.stop();
		logStateIfChanged();
	}

	/**
	 * One tick: decide STOPPED or DRIVING, then read the sticks once, apply the deadband and
	 * clamp once, and command the drivetrain once.
	 */
	@Override
	public void update(Input input) {
		drivetrain.updateOperatorPerspective();
		// No usable controller: stop here, before any stick value is read.
		if (nextState(input) == DriveState.STOPPED) {
			commandStop();
			return;
		}

		DriveInput demand = inputMapper.apply(input);
		if (demand == null) {
			commandStop();
			return;
		}

		// The deadband is applied here and nowhere else, so it is applied exactly once.
		double forward = applyDeadbandAndClamp(demand.forward(), config.deadband());
		double left = applyDeadbandAndClamp(demand.left(), config.deadband());
		double rotation = applyDeadbandAndClamp(demand.rotation(), config.deadband());
		if (forward == 0.0 && left == 0.0 && rotation == 0.0) {
			commandStop();
			return;
		}

		// Stick values are in [-1, 1], so each one scales its own limit directly.
		drivetrain.driveFieldCentric(
			forward * config.maxLinearSpeedMetersPerSecond(),
			left * config.maxLinearSpeedMetersPerSecond(),
			rotation * config.maxAngularSpeedRadiansPerSecond());
		setCurrentState(DriveState.DRIVING);
		logStateIfChanged();
	}

	/**
	 * Convenience mapper for the Driver Station gamepad input snapshot.
	 * @param input teleop snapshot, or null outside teleop
	 * @return normalized chassis demand, or zero demand when there is no driver
	 */
	public static DriveInput mapGamepadInput(Input input) {
		if (input == null || !input.isDriverControllerConnected()) {
			return new DriveInput(0.0, 0.0, 0.0);
		}
		return new DriveInput(input.getAxisValue(AxialInput.DRIVETRAIN_DRIVE_X),
			input.getAxisValue(AxialInput.DRIVETRAIN_DRIVE_Y),
			input.getAxisValue(AxialInput.DRIVETRAIN_ROTATE));
	}

	/**
	 * Construct validated speed limits using Phoenix Tuner X measured speed and module radius.
	 * @param measuredMaxLinearSpeedMetersPerSecond generated free speed, in meters per second
	 * @param maximumLinearSpeedScale fraction of the measured speed to allow
	 * @param maximumModuleRadiusMeters farthest module distance from the robot center
	 * @param deadband per-axis normalized stick deadband
	 * @return validated limits with the angular limit derived from linear speed and radius
	 */
	public static Config configFromGeometry(
		double measuredMaxLinearSpeedMetersPerSecond,
		double maximumLinearSpeedScale,
		double maximumModuleRadiusMeters,
		double deadband) {
		if (!Double.isFinite(measuredMaxLinearSpeedMetersPerSecond)
			|| measuredMaxLinearSpeedMetersPerSecond <= 0.0) {
			throw new IllegalArgumentException(
				"Generated maximum linear speed must be finite and positive");
		}
		if (!Double.isFinite(maximumLinearSpeedScale)
			|| maximumLinearSpeedScale <= 0.0 || maximumLinearSpeedScale > 1.0) {
			throw new IllegalArgumentException("Maximum linear speed scale must be in (0, 1]");
		}
		if (!Double.isFinite(maximumModuleRadiusMeters) || maximumModuleRadiusMeters <= 0.0) {
			throw new IllegalArgumentException(
				"Generated module radius must be finite and positive");
		}

		double maxLinearSpeed = measuredMaxLinearSpeedMetersPerSecond * maximumLinearSpeedScale;
		return new Config(maxLinearSpeed, maxLinearSpeed / maximumModuleRadiusMeters, deadband);
	}

	@Override
	protected DriveState nextState(Input input) {
		return input == null || !input.isDriverControllerConnected()
			? DriveState.STOPPED : DriveState.DRIVING;
	}

	private void commandStop() {
		drivetrain.stop();
		setCurrentState(DriveState.STOPPED);
		logStateIfChanged();
	}

	/** Write the state log only when the value changes; a repeat write costs the loop time. */
	private void logStateIfChanged() {
		DriveState state = getCurrentState();
		if (state != lastLoggedState) {
			lastLoggedState = state;
			Logger.recordOutput(LoggingConstants.DRIVETRAIN_FSM_STATE, state.toString());
		}
	}

	static double applyDeadbandAndClamp(double value, double deadband) {
		if (!Double.isFinite(value)) {
			return 0.0;
		}
		return MathUtil.applyDeadband(Math.max(-1.0, Math.min(1.0, value)), deadband);
	}
}
