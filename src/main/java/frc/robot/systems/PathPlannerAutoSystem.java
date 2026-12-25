package frc.robot.systems;

import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.tunable.Selectable;
import frc.robot.constants.AutonomousConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** PathPlanner owns drive output only during autonomous; teleop remains manually ticked. */
public final class PathPlannerAutoSystem {
	private static final double MODULE_LOCATION_TOLERANCE_METERS = 0.001;
	private static final int SWERVE_MODULE_COUNT = 4;

	private final Selectable<Command> chooser;
	private final Runnable stopDrive;
	private final Runnable resetMechanisms;
	private final BooleanSupplier autonomousEnabled;
	private final Timer autoTimer = new Timer();
	private Command activeCommand;
	private boolean runtimeFailed;

	/**
	 * Configure and preload GUI autos; callers must isolate failure from teleop initialization.
	 * @param drivetrain drivetrain supplying pose, speeds, and PathPlanner output
	 * @param resetMechanisms callback that returns shared mechanisms to their safe states
	 * @return the preloaded auto system
	 * @throws Exception when the PathPlanner GUI settings are missing or invalid
	 */
	public static PathPlannerAutoSystem create(
		CommandSwerveDrivetrain drivetrain, Runnable resetMechanisms) throws Exception {
		RobotConfig config = RobotConfig.fromGUISettings();
		validateConfig(config, drivetrain.getModuleLocations());
		AutoBuilder.configure(
			drivetrain::getPose,
			drivetrain::resetPose,
			drivetrain::getRobotRelativeSpeeds,
			drivetrain::driveRobotRelative,
			new PPHolonomicDriveController(
				new PIDConstants(AutonomousConstants.TRANSLATION_KP, 0.0, 0.0),
				new PIDConstants(AutonomousConstants.ROTATION_KP, 0.0, 0.0)),
			config,
			() -> shouldFlipPaths(MatchState.getAlliance()),
			drivetrain);
		// Robot.initializeMechanisms() registers the named commands before this call.
		return new PathPlannerAutoSystem(
			AutoBuilder.buildAutoChooser(), drivetrain::stop, resetMechanisms);
	}

	// Separate command lifecycle from CAN hardware so stops and cancellation can be tested.
	PathPlannerAutoSystem(Selectable<Command> autoChooser, Runnable driveStopper) {
		this(autoChooser, driveStopper, () -> { });
	}

	/**
	 * Bind preloaded commands to drive stop and shared-mechanism reset callbacks.
	 * @param autoChooser dashboard selector for the preloaded routines
	 * @param driveStopper callback that immediately commands zero drive output
	 * @param mechanismReset callback that resets every shared mechanism
	 */
	public PathPlannerAutoSystem(
		Selectable<Command> autoChooser, Runnable driveStopper, Runnable mechanismReset) {
		this(autoChooser, driveStopper, mechanismReset, RobotState::isAutonomousEnabled);
	}

	PathPlannerAutoSystem(
		Selectable<Command> autoChooser, Runnable driveStopper, Runnable mechanismReset,
		BooleanSupplier autonomousEnabled) {
		this.chooser = Objects.requireNonNull(autoChooser, "chooser");
		this.stopDrive = Objects.requireNonNull(driveStopper, "stopDrive");
		this.resetMechanisms = Objects.requireNonNull(mechanismReset, "resetMechanisms");
		this.autonomousEnabled = Objects.requireNonNull(autonomousEnabled, "autonomousEnabled");
	}

	/**
	 * Tunable selector; the default is PathPlanner's nonmoving "None" option.
	 * @return the selector published to the dashboard
	 */
	public Selectable<Command> getChooser() {
		return chooser;
	}

	/** Schedule the preloaded selection once at autonomous entry. */
	public void start() {
		cancel();
		if (runtimeFailed) {
			return;
		}
		activeCommand = chooser.getSelected();
		if (activeCommand != null) {
			autoTimer.restart();
			try {
				// Teleop disables the scheduler so stray commands cannot queue; re-arm it for auto.
				CommandScheduler.getInstance().enable();
				CommandScheduler.getInstance().schedule(activeCommand);
				if (!activeCommand.isScheduled()) {
					cancel();
				}
			} catch (RuntimeException error) {
				cancel();
				throw error;
			}
		}
	}

	/**
	 * Whether shared mechanisms may execute autonomous outputs this loop.
	 * @return true while an autonomous routine is scheduled and enabled
	 */
	public boolean isRunning() {
		return activeCommand != null && !runtimeFailed && activeCommand.isScheduled()
			&& autonomousEnabled.getAsBoolean();
	}

	/** Tick only in autonomous; stop after completion, interruption, or the 15-second deadline. */
	public void update() {
		try {
			if (activeCommand == null) {
				stopDrive.run();
				return;
			}
			if (!autonomousEnabled.getAsBoolean()
				|| !activeCommand.isScheduled()
				|| autoTimer.hasElapsed(AutonomousConstants.TIMEOUT_SECONDS)) {
				cancel();
				return;
			}
			CommandScheduler.getInstance().run();
			if (!activeCommand.isScheduled()) {
				cancel();
			}
		} catch (RuntimeException error) {
			// An exception inside run() can leave scheduler queues inconsistent.
			// Do not run it again.
			runtimeFailed = true;
			CommandScheduler.getInstance().disable();
			cancel();
			DriverStationErrors.reportError(
				"PathPlanner auto stopped after a runtime failure; "
					+ "restart robot code before retrying: " + error,
				error.getStackTrace());
		}
	}

	/** Cancel commands, then immediately stop drive and reset even completed one-shot actions. */
	public void cancel() {
		activeCommand = null;
		autoTimer.stop();
		try {
			// This template uses the global command scheduler exclusively for autonomous.
			CommandScheduler.getInstance().cancelAll();
		} catch (RuntimeException error) {
			runtimeFailed = true;
			CommandScheduler.getInstance().disable();
			DriverStationErrors.reportError(
				"Autonomous cancellation failed; restart robot code before retrying: " + error,
				error.getStackTrace());
		} finally {
			// Attempt both cleanup operations even when command end() or drive stop fails.
			try {
				stopDrive.run();
			} catch (RuntimeException error) {
				reportCleanupFailure("drivetrain stop", error);
			} finally {
				try {
					resetMechanisms.run();
				} catch (RuntimeException error) {
					reportCleanupFailure("mechanism reset", error);
				}
			}
		}
	}

	private void reportCleanupFailure(String operation, RuntimeException error) {
		runtimeFailed = true;
		CommandScheduler.getInstance().disable();
		DriverStationErrors.reportError("Autonomous " + operation
			+ " failed; restart robot code before retrying: " + error, error.getStackTrace());
	}

	static boolean shouldFlipPaths(Optional<Alliance> alliance) {
		return alliance.orElse(Alliance.BLUE) == Alliance.RED;
	}

	/**
	 * Reject incorrect GUI physics or module ordering rather than attempting unsafe following.
	 * @param config PathPlanner robot configuration loaded from the GUI settings
	 * @param moduleLocations generated module locations in FL, FR, BL, BR order
	 */
	static void validateConfig(RobotConfig config, Translation2d[] moduleLocations) {
		if (!config.isHolonomic || config.numModules != SWERVE_MODULE_COUNT
			|| moduleLocations.length != SWERVE_MODULE_COUNT) {
			throw new IllegalArgumentException(
				"PathPlanner requires four swerve modules in FL, FR, BL, BR order");
		}
		requirePositive(config.massKG, "Robot mass");
		requirePositive(config.MOI, "Robot moment of inertia");
		requirePositive(config.moduleConfig.wheelRadiusMeters, "Wheel radius");
		requirePositive(config.moduleConfig.maxDriveVelocityMPS, "Maximum drive speed");
		requirePositive(config.moduleConfig.wheelCOF, "Wheel coefficient of friction");
		requirePositive(config.moduleConfig.driveCurrentLimit, "Drive current limit");
		for (int index = 0; index < moduleLocations.length; index++) {
			Translation2d expected = moduleLocations[index];
			Translation2d configured = config.moduleLocations[index];
			if (!Double.isFinite(expected.getX()) || !Double.isFinite(expected.getY())
				|| !Double.isFinite(configured.getX()) || !Double.isFinite(configured.getY())
				|| expected.getNorm() <= 0.0 || configured.getNorm() <= 0.0
				|| configured.getDistance(expected) > MODULE_LOCATION_TOLERANCE_METERS) {
				throw new IllegalArgumentException("PathPlanner module " + index
					+ " location/order does not match TunerConstants");
			}
		}
	}

	private static void requirePositive(double value, String name) {
		if (!Double.isFinite(value) || value <= 0.0) {
			throw new IllegalArgumentException(name + " must be finite and positive");
		}
	}
}
