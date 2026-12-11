// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import org.littletonrobotics.junction.LoggedRobot;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.Supplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.constants.RobotIntegrationConstants;
import frc.robot.constants.VisionConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.input.Input;
import frc.robot.input.InputTypes.ButtonInput;
import frc.robot.input.TeleopInput;
import frc.robot.motors.MotorManager;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.systems.DrivetrainFSMSystem;
import frc.robot.systems.FSMSystem;
import frc.robot.systems.NamedStateCommands;
import frc.robot.systems.PathPlannerAutoSystem;
import frc.robot.systems.TestFSMSystem;
import frc.robot.systems.VisionFSMSystem;

/**
 * Robot lifecycle for Phoenix swerve, Xbox teleop, PathPlanner auto, and optional Limelight.
 * Drivetrain hardware comes from unmodified robot-specific Phoenix Tuner X output;
 * autonomous physics and routines come from the PathPlanner GUI.
 */
public class Robot extends LoggedRobot {
	private static boolean loggingConfigured;

	private TeleopInput input;
	private final Field2d field = new Field2d();

	private CommandSwerveDrivetrain drivetrain;
	private DrivetrainFSMSystem drivetrainFSM;
	private VisionFSMSystem visionFSM;
	private PathPlannerAutoSystem autonomousSystem;
	private TestFSMSystem testMechanism;
	private final List<FSMSystem<?>> mechanisms = new ArrayList<>();
	private final Map<FSMSystem<?>, Object> mechanismLoggedStates = new IdentityHashMap<>();
	private boolean mechanismRegistrationClosed;
	private boolean mechanismFaulted;
	private boolean mechanismControllerWasConnected;
	private int visionReadFailures;
	private String lastVisionFailure = "";

	/** Configure AdvantageKit logging before any robot devices are constructed. */
	public Robot() {
		// Logging crashed robot code once. Test it on your robot before you rely on it.
		configureLogging();
	}

	/** Start AdvantageKit once before any robot devices are initialized. */
	private static synchronized void configureLogging() {
		if (loggingConfigured) {
			return;
		}
		Logger.recordMetadata("Project", "FRC Swerve Robot");
		Logger.addDataReceiver(new NT4Publisher());
		Logger.start();
		loggingConfigured = true;
	}

	@Override
	public void robotInit() {
		// Phoenix logs signals to hoot files by default. Nothing here reads them, and the
		// logging costs loop time on a roboRIO that is already busy.
		try {
			StatusCode status = SignalLogger.enableAutoLogging(false);
			if (!status.isOK()) {
				report("Phoenix signal logging is still on: " + status.getName());
			}
		} catch (RuntimeException error) {
			report("Could not turn off Phoenix signal logging: " + error);
		}
		input = new TeleopInput();
		SmartDashboard.putData("Field", field);
		SendableChooser<Command> unavailableChooser = new SendableChooser<>();
		unavailableChooser.setDefaultOption("None", Commands.none());
		SmartDashboard.putData("Auto Chooser", unavailableChooser);
		SmartDashboard.putBoolean("Auto/Ready", false);
		try {
			initializeMechanisms();
		} catch (RuntimeException error) {
			mechanismFaulted = true;
			report("Mechanism initialization failed: " + error);
			cancelAutoAndReset();
		} finally {
			mechanismRegistrationClosed = true;
		}
		initializeFromTunerConstants();
	}

	/**
	 * Construct/register robot-specific mechanisms and PathPlanner NamedCommands here.
	 * Called before autos are loaded. Replace the test mechanism with real ones.
	 */
	protected void initializeMechanisms() {
		testMechanism = new TestFSMSystem();
		registerMechanism(testMechanism);
		NamedStateCommands.register("Test", testMechanism, TestFSMSystem.FSMState.class);
	}

	/**
	 * Add a shared mechanism once; drivetrain and vision keep their dedicated lifecycle.
	 * @param mechanism mechanism to tick and reset with the other shared mechanisms
	 */
	protected final void registerMechanism(FSMSystem<?> mechanism) {
		Objects.requireNonNull(mechanism, "mechanism");
		if (mechanismRegistrationClosed) {
			throw new IllegalStateException(
				"Register mechanisms before loading autonomous routines");
		}
		if (mechanism instanceof DrivetrainFSMSystem || mechanism instanceof VisionFSMSystem) {
			throw new IllegalArgumentException("Drivetrain and vision are not shared mechanisms");
		}
		if (mechanisms.stream().anyMatch(existing -> existing == mechanism)) {
			throw new IllegalArgumentException("Mechanism instance is already registered");
		}
		mechanisms.add(mechanism);
	}

	private void initializeFromTunerConstants() {
		CommandSwerveDrivetrain initializedDrivetrain = null;
		try {
			initializedDrivetrain = TunerConstants.createDrivetrain();
			DrivetrainFSMSystem.Config driveConfig = DrivetrainFSMSystem.configFromGeometry(
				TunerConstants.kSpeedAt12Volts.in(Units.MetersPerSecond),
				RobotIntegrationConstants.MAX_LINEAR_SPEED_SCALE,
				initializedDrivetrain.getMaximumModuleRadiusMeters(),
				RobotIntegrationConstants.DRIVER_DEADBAND);

			drivetrain = initializedDrivetrain;
			drivetrainFSM = new DrivetrainFSMSystem(
				drivetrain,
				driveConfig,
				DrivetrainFSMSystem::mapXboxInput);
		} catch (RuntimeException error) {
			drivetrainFSM = null;
			visionFSM = null;
			drivetrain = null;
			if (initializedDrivetrain != null) {
				try {
					initializedDrivetrain.close();
				} catch (RuntimeException closeError) {
					error.addSuppressed(closeError);
				}
			}
			report(
				"Drivetrain did not start. Check CAN IDs, module order, and TunerConstants. "
					+ "Details: " + error);
			return;
		}

		try {
			autonomousSystem = PathPlannerAutoSystem.create(drivetrain, this::resetMechanisms);
			SmartDashboard.putData("Auto Chooser", autonomousSystem.getChooser());
			SmartDashboard.putBoolean("Auto/Ready", true);
		} catch (Exception error) {
			autonomousSystem = null;
			report(
				"Autos are not available. Teleop still works. Check "
					+ "pathplanner/settings.json and the autos in the deploy folder. "
					+ "Details: " + error);
		}

		try {
			visionFSM = createVisionIfEnabled(
				RobotIntegrationConstants.ENABLE_LIMELIGHT_VISION,
				() -> new VisionFSMSystem(drivetrain, getVisionConfig()));
		} catch (RuntimeException error) {
			visionFSM = null;
			report(
				"Limelight vision did not start. The drivetrain still works. "
					+ "Details: " + error);
		}
	}

	/**
	 * Lazily create the camera integration so the disabled path has no side effects.
	 * @param enabled whether Limelight vision is configured for this robot
	 * @param visionFactory factory invoked only when vision is enabled
	 * @return the created vision FSM, or null when vision is disabled
	 */
	static VisionFSMSystem createVisionIfEnabled(
		boolean enabled,
		Supplier<VisionFSMSystem> visionFactory) {
		Objects.requireNonNull(visionFactory, "visionFactory");
		return enabled ? Objects.requireNonNull(visionFactory.get(), "visionFactory result") : null;
	}

	/**
	 * Report failures on hardware and warnings in simulation so desktop tests stay readable.
	 * @param message diagnostic text to publish to the Driver Station
	 */
	private void report(String message) {
		if (RobotBase.isReal()) {
			DriverStation.reportError(message, false);
		} else {
			DriverStation.reportWarning(message, false);
		}
	}

	/**
	 * Camera settings used only when
	 * {@link RobotIntegrationConstants#ENABLE_LIMELIGHT_VISION} is true.
	 * @return default camera configuration for the configured Limelight
	 */
	protected VisionFSMSystem.Config getVisionConfig() {
		// Defaults assume the camera mounting transform is configured in Limelight Web UI.
		return VisionFSMSystem.Config.defaults(
			RobotIntegrationConstants.LIMELIGHT_NAME,
			RobotIntegrationConstants.APRILTAG_PIPELINE);
	}

	@Override
	public void autonomousInit() {
		cancelAutoAndReset();
		if (drivetrainFSM != null) {
			drivetrainFSM.reset();
		}
		if (visionFSM != null) {
			visionFSM.reset();
		}
		if (autonomousSystem != null && !mechanismFaulted) {
			try {
				autonomousSystem.start();
			} catch (RuntimeException error) {
				cancelAutoAndReset();
				report("The auto did not start: " + error);
			}
		}
	}

	@Override
	public void autonomousPeriodic() {
		if (autonomousSystem != null) {
			autonomousSystem.update();
			if (autonomousSystem.isRunning()) {
				updateMechanisms(null);
			}
		} else if (drivetrainFSM != null) {
			drivetrainFSM.update(null);
		}
		updateVisionSafely();
	}

	@Override
	public void teleopInit() {
		cancelAutoAndReset();
		// Teleop never ticks the scheduler; disabling it keeps a stray scheduled command visible.
		CommandScheduler.getInstance().disable();
		input.synchronize();
		mechanismControllerWasConnected = input.isMechanismControllerConnected();
		if (drivetrainFSM != null) {
			drivetrainFSM.reset();
		}
		if (visionFSM != null) {
			visionFSM.reset();
		}
	}

	@Override
	public void teleopPeriodic() {
		input.poll();
		if (drivetrain != null && input.getButtonPressed(ButtonInput.DRIVETRAIN_RESEED)) {
			drivetrain.seedFieldCentric();
		}
		if (drivetrainFSM != null) {
			drivetrainFSM.update(input);
		}
		boolean mechanismConnected = input.isMechanismControllerConnected();
		if (mechanismControllerWasConnected && !mechanismConnected) {
			try {
				resetMechanisms();
			} catch (RuntimeException error) {
				report("The mechanism controller disconnected and the reset failed: " + error);
			}
		}
		// Keep ticking without input: sensor/timer transitions must survive a missing controller.
		updateMechanisms(mechanismConnected ? input : null);
		mechanismControllerWasConnected = mechanismConnected;
		updateVisionSafely();
	}

	@Override
	public void disabledInit() {
		cancelAutoAndReset();
		if (drivetrainFSM != null) {
			drivetrainFSM.update(null);
		}
	}

	@Override
	public void disabledPeriodic() {
		if (drivetrainFSM != null) {
			drivetrainFSM.update(null);
		}
		updateVisionSafely();
	}

	@Override
	public void testInit() {
		cancelAutoAndReset();
		if (drivetrainFSM != null) {
			drivetrainFSM.reset();
		}
		if (visionFSM != null) {
			visionFSM.reset();
		}
	}

	@Override
	public void testPeriodic() {
		if (drivetrainFSM != null) {
			drivetrainFSM.update(null);
		}
		updateVisionSafely();
	}

	@Override
	public void robotPeriodic() {
		if (drivetrain != null) {
			field.setRobotPose(drivetrain.getPose());
		}
		MotorManager.update();
	}

	/** Cancel the active auto and always leave shared mechanisms in their safe reset state. */
	private void cancelAutoAndReset() {
		if (autonomousSystem != null) {
			autonomousSystem.cancel();
			return;
		}
		try {
			resetMechanisms();
		} catch (RuntimeException error) {
			report("Mechanism cleanup failed: " + error);
		}
	}

	private void updateMechanisms(Input mechanismInput) {
		if (mechanismFaulted) {
			return;
		}
		try {
			for (FSMSystem<?> mechanism : mechanisms) {
				mechanism.update(mechanismInput);
				logMechanismState(mechanism);
			}
		} catch (RuntimeException error) {
			mechanismFaulted = true;
			cancelAutoAndReset();
			report(
				"A mechanism update failed. Mechanisms stay stopped until robot code "
					+ "restarts: " + error);
		}
	}

	private void logMechanismState(FSMSystem<?> mechanism) {
		Object state = mechanism.getCurrentState();
		if (!Objects.equals(state, mechanismLoggedStates.get(mechanism))) {
			mechanismLoggedStates.put(mechanism, state);
			Logger.recordOutput(
				"Mechanism/" + mechanism.getClass().getSimpleName() + "/State",
				String.valueOf(state));
		}
	}

	final void resetMechanisms() {
		RuntimeException failure = null;
		for (FSMSystem<?> mechanism : mechanisms) {
			try {
				mechanism.reset();
			} catch (RuntimeException error) {
				mechanismFaulted = true;
				if (failure == null) {
					failure = new IllegalStateException(
						"One or more mechanisms could not reset safely");
				}
				failure.addSuppressed(error);
			}
		}
		if (failure != null) {
			throw failure;
		}
	}

	private void updateVisionSafely() {
		if (visionFSM == null) {
			return;
		}
		try {
			visionFSM.update(null);
			visionReadFailures = 0;
		} catch (RuntimeException error) {
			visionReadFailures++;
			String detail = describeVisionFailure(error);
			if (!detail.equals(lastVisionFailure)) {
				lastVisionFailure = detail;
				report("Limelight read failed. The robot will try again next loop. " + detail);
			}
			if (visionReadFailures >= VisionConstants.MAX_CONSECUTIVE_READ_FAILURES) {
				visionFSM = null;
				report(
					"Limelight vision stopped after repeated read failures. Drive still "
						+ "works: " + detail);
			}
		}
	}

	private static String describeVisionFailure(RuntimeException error) {
		StackTraceElement[] trace = error.getStackTrace();
		String type = error.getClass().getSimpleName();
		if (trace.length == 0) {
			return type;
		}
		StackTraceElement frame = trace[0];
		return type + " at " + frame.getClassName() + "." + frame.getMethodName()
			+ "(" + frame.getFileName() + ":" + frame.getLineNumber() + ")";
	}

	@Override
	public void close() {
		try {
			cancelAutoAndReset();
		} finally {
			try {
				if (drivetrain != null) {
					drivetrain.close();
				}
			} finally {
				super.close();
			}
		}
	}
}
