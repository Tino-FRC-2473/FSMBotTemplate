package frc.robot.subsystems;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.pathplanner.lib.util.DriveFeedforwards;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.command2.Subsystem;
import org.wpilib.units.Units;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;

/**
 * Shared Phoenix 6 behavior for the standard 2026 Phoenix Tuner X generated constants.
 * Tuner X's unmodified {@code TunerConstants.java} constructs this class and supplies all
 * robot-specific device types, CAN configuration, module constants, offsets, and gains.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
	private static final double SIM_LOOP_PERIOD_SECONDS = 0.005;
	private static final Rotation2d BLUE_OPERATOR_FORWARD = Rotation2d.ZERO;
	private static final double SIMULATION_FIELD_LENGTH_METERS = 16.54;
	private static final double SIMULATION_FIELD_WIDTH_METERS = 8.07;
	private static final Pose2d SIMULATION_STARTING_POSE = new Pose2d(
		SIMULATION_FIELD_LENGTH_METERS / 2.0,
		SIMULATION_FIELD_WIDTH_METERS / 2.0,
		Rotation2d.ZERO);

	private final SwerveRequest.FieldCentric fieldCentricRequest = new SwerveRequest.FieldCentric()
		.withDriveRequestType(DriveRequestType.OpenLoopVoltage)
		.withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective);
	private final SwerveRequest.ApplyRobotVelocity autonomousRequest =
		new SwerveRequest.ApplyRobotVelocity().withDriveRequestType(DriveRequestType.Velocity);
	private Notifier simNotifier;
	private double lastSimTimeSeconds;
	private static final double DETAILED_LOG_PERIOD_SECONDS = 0.05;
	private static final double CONTROL_LOOP_PERIOD_SECONDS = 0.020;
	private static final String SEEDED_POSE_LOG_KEY = "Drivetrain/Localization/SeededPose";
	private static final double MILLISECONDS_PER_SECOND = 1000.0;
	private final String[] moduleNames = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};
	private double lastDetailedLogTimestampSeconds = Double.NEGATIVE_INFINITY;
	private volatile double commandedVxMetersPerSecond;
	private volatile double commandedVyMetersPerSecond;
	private volatile double commandedOmegaRadiansPerSecond;

	/**
	 * Create the drivetrain from Phoenix Tuner X generated constants.
	 * @param drivetrainConstants CAN bus and pigeon configuration
	 * @param modules generated per-module constants in FL, FR, BL, BR order
	 */
	public CommandSwerveDrivetrain(
		SwerveDrivetrainConstants drivetrainConstants,
		SwerveModuleConstants<?, ?, ?>... modules) {
		super(drivetrainConstants, modules);
		// Blue is the safe fallback until Driver Station alliance data arrives.
		setOperatorForwardDirectionCustom(BLUE_OPERATOR_FORWARD);
		registerTelemetry(this::logDrivetrainTelemetry);
		if (Utils.isSimulation()) {
			resetPose(SIMULATION_STARTING_POSE);
			startSimulationThread();
		}
	}

	/**
	 * Apply a field-relative chassis velocity.
	 * @param velocityX forward velocity in meters per second
	 * @param velocityY left velocity in meters per second
	 * @param angularRate counterclockwise rotation in radians per second
	 */
	public void driveFieldCentric(double velocityX, double velocityY, double angularRate) {
		commandedVxMetersPerSecond = velocityX;
		commandedVyMetersPerSecond = velocityY;
		commandedOmegaRadiansPerSecond = angularRate;
		setControl(fieldCentricRequest
			.withVelocityX(velocityX)
			.withVelocityY(velocityY)
			.withRotationalRate(angularRate));
	}

	/**
	 * Measured chassis speeds in the robot frame, independent of alliance perspective.
	 * @return measured robot-relative chassis speeds
	 */
	public ChassisVelocities getRobotRelativeSpeeds() {
		return getState().Velocity;
	}

	/**
	 * Apply PathPlanner velocities and per-module force feedforwards in FL, FR, BL, BR order.
	 * @param speeds robot-relative chassis speeds
	 * @param feedforwards per-module force feedforwards from PathPlanner
	 */
	public void driveRobotRelative(ChassisVelocities speeds, DriveFeedforwards feedforwards) {
		commandedVxMetersPerSecond = speeds.vx;
		commandedVyMetersPerSecond = speeds.vy;
		commandedOmegaRadiansPerSecond = speeds.omega;
		Logger.recordOutput("Drivetrain/Chassis/PathPlannerFeedforwardX_N",
			feedforwards.robotRelativeForcesXNewtons());
		Logger.recordOutput("Drivetrain/Chassis/PathPlannerFeedforwardY_N",
			feedforwards.robotRelativeForcesYNewtons());
		setControl(autonomousRequest
			.withVelocity(speeds.discretize(CONTROL_LOOP_PERIOD_SECONDS))
			.withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
			.withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
	}

	/** Command zero chassis velocity. */
	public void stop() {
		driveFieldCentric(0.0, 0.0, 0.0);
	}

	/**
	 * Log chassis state on every Phoenix odometry update and detailed signals at 20 Hz.
	 * @param state Phoenix odometry snapshot delivered by the drivetrain
	 */
	private void logDrivetrainTelemetry(SwerveDriveState state) {
		Logger.recordOutput("Drivetrain/Chassis/Pose", state.Pose);
		Logger.recordOutput("Drivetrain/Chassis/PoseX_m", state.Pose.getX());
		Logger.recordOutput("Drivetrain/Chassis/PoseY_m", state.Pose.getY());
		Logger.recordOutput(
			"Drivetrain/Chassis/Heading_deg", state.Pose.getRotation().getDegrees());
		Logger.recordOutput("Drivetrain/Chassis/RawHeading_deg", state.RawHeading.getDegrees());
		Logger.recordOutput("Drivetrain/Chassis/MeasuredVx_mps", state.Velocity.vx);
		Logger.recordOutput("Drivetrain/Chassis/MeasuredVy_mps", state.Velocity.vy);
		Logger.recordOutput(
			"Drivetrain/Chassis/MeasuredOmega_radps", state.Velocity.omega);
		Logger.recordOutput("Drivetrain/Chassis/CommandedVx_mps", commandedVxMetersPerSecond);
		Logger.recordOutput("Drivetrain/Chassis/CommandedVy_mps", commandedVyMetersPerSecond);
		Logger.recordOutput(
			"Drivetrain/Chassis/CommandedOmega_radps", commandedOmegaRadiansPerSecond);
		Logger.recordOutput(
			"Drivetrain/Chassis/OdometryPeriod_ms",
			state.OdometryPeriod * MILLISECONDS_PER_SECOND);
		Logger.recordOutput("Drivetrain/Chassis/SuccessfulDaqs", state.SuccessfulDaqs);
		Logger.recordOutput("Drivetrain/Chassis/FailedDaqs", state.FailedDaqs);
		Logger.recordOutput("Drivetrain/Chassis/OdometryValid", isOdometryValid());
		Logger.recordOutput(
			"Drivetrain/Chassis/BatteryVoltage", RobotController.getBatteryVoltage());

		if (state.ModuleVelocities == null
			|| state.ModuleTargets == null
			|| state.ModulePositions == null) {
			return;
		}
		for (int index = 0; index < moduleNames.length && index < state.ModuleVelocities.length
			&& index < state.ModuleTargets.length
			&& index < state.ModulePositions.length; index++) {
			String modulePath = "Drivetrain/Modules/" + moduleNames[index];
			SwerveModuleVelocity measured = state.ModuleVelocities[index];
			var target = state.ModuleTargets[index];
			var position = state.ModulePositions[index];
			Logger.recordOutput(modulePath + "/MeasuredSpeed_mps", measured.velocity);
			Logger.recordOutput(modulePath + "/MeasuredAngle_deg", measured.angle.getDegrees());
			Logger.recordOutput(modulePath + "/TargetSpeed_mps", target.velocity);
			Logger.recordOutput(modulePath + "/TargetAngle_deg", target.angle.getDegrees());
			Logger.recordOutput(modulePath + "/DriveDistance_m", position.distance);
			Logger.recordOutput(
				modulePath + "/ModulePositionAngle_deg", position.angle.getDegrees());
		}

		if (state.Timestamp - lastDetailedLogTimestampSeconds < DETAILED_LOG_PERIOD_SECONDS) {
			return;
		}
		lastDetailedLogTimestampSeconds = state.Timestamp;
		logGyroTelemetry();
		SwerveModule<TalonFX, TalonFX, CANcoder>[] modules = getModules();
		for (int index = 0; index < modules.length && index < moduleNames.length; index++) {
			logModuleHardware(moduleNames[index], modules[index]);
		}
	}

	private void logModuleHardware(String name, SwerveModule<TalonFX, TalonFX, CANcoder> module) {
		String root = "Drivetrain/Modules/" + name;
		logMotor(root + "/DriveMotor", module.getDriveMotor());
		logMotor(root + "/SteerMotor", module.getSteerMotor());

		CANcoder encoder = module.getEncoder();
		String encoderRoot = root + "/SteerEncoder";
		Logger.recordOutput(encoderRoot + "/Connected", encoder.isConnected());
		logSignal(encoderRoot + "/AbsolutePosition", encoder.getAbsolutePosition());
		logSignal(encoderRoot + "/Position", encoder.getPosition());
		logSignal(encoderRoot + "/Velocity", encoder.getVelocity());
		logSignal(encoderRoot + "/SupplyVoltage", encoder.getSupplyVoltage());
		Logger.recordOutput(
			encoderRoot + "/MagnetHealth", encoder.getMagnetHealth().getValue().toString());
		Logger.recordOutput(encoderRoot + "/Faults", encoder.getFaultField().getValue().toString());
		Logger.recordOutput(
			encoderRoot + "/StickyFaults", encoder.getStickyFaultField().getValue().toString());
	}

	private void logMotor(String root, TalonFX motor) {
		Logger.recordOutput(root + "/Connected", motor.isConnected());
		logSignal(root + "/Position", motor.getPosition());
		logSignal(root + "/Velocity", motor.getVelocity());
		logSignal(root + "/Acceleration", motor.getAcceleration());
		logSignal(root + "/RotorPosition", motor.getRotorPosition());
		logSignal(root + "/RotorVelocity", motor.getRotorVelocity());
		logSignal(root + "/MotorVoltage", motor.getMotorVoltage());
		logSignal(root + "/SupplyVoltage", motor.getSupplyVoltage());
		logSignal(root + "/SupplyCurrent", motor.getSupplyCurrent());
		logSignal(root + "/StatorCurrent", motor.getStatorCurrent());
		logSignal(root + "/DutyCycle", motor.getDutyCycle());
		logSignal(root + "/DeviceTemperature", motor.getDeviceTemp());
		logSignal(root + "/ProcessorTemperature", motor.getProcessorTemp());
		logSignal(root + "/ClosedLoopReference", motor.getClosedLoopReference());
		logSignal(root + "/ClosedLoopError", motor.getClosedLoopError());
		logSignal(root + "/ClosedLoopOutput", motor.getClosedLoopOutput());
		logSignal(root + "/ClosedLoopFeedForward", motor.getClosedLoopFeedForward());
		Logger.recordOutput(root + "/ControlMode", motor.getControlMode().getValue().toString());
		Logger.recordOutput(root + "/Faults", motor.getFaultField().getValue().toString());
		Logger.recordOutput(
			root + "/StickyFaults", motor.getStickyFaultField().getValue().toString());
	}

	private void logGyroTelemetry() {
		Pigeon2 gyro = getPigeon();
		String root = "Drivetrain/Gyro";
		Rotation3d rotation = gyro.getRotation3d();
		Logger.recordOutput(root + "/Connected", gyro.isConnected());
		Logger.recordOutput(root + "/Rotation", rotation);
		Logger.recordOutput(root + "/Yaw_deg", Math.toDegrees(rotation.getZ()));
		Logger.recordOutput(root + "/Pitch_deg", Math.toDegrees(rotation.getY()));
		Logger.recordOutput(root + "/Roll_deg", Math.toDegrees(rotation.getX()));
		logSignal(root + "/YawSignal", gyro.getYaw());
		logSignal(root + "/PitchSignal", gyro.getPitch());
		logSignal(root + "/RollSignal", gyro.getRoll());
		logSignal(root + "/AngularVelocityX", gyro.getAngularVelocityXDevice());
		logSignal(root + "/AngularVelocityY", gyro.getAngularVelocityYDevice());
		logSignal(root + "/AngularVelocityZ", gyro.getAngularVelocityZDevice());
		logSignal(root + "/AccelerationX", gyro.getAccelerationX());
		logSignal(root + "/AccelerationY", gyro.getAccelerationY());
		logSignal(root + "/AccelerationZ", gyro.getAccelerationZ());
		logSignal(root + "/SupplyVoltage", gyro.getSupplyVoltage());
		logSignal(root + "/Temperature", gyro.getTemperature());
		Logger.recordOutput(root + "/Faults", gyro.getFaultField().getValue().toString());
		Logger.recordOutput(
			root + "/StickyFaults", gyro.getStickyFaultField().getValue().toString());
	}

	private static void logSignal(String key, StatusSignal<?> signal) {
		String leafName = key.substring(key.lastIndexOf('/') + 1);
		String parentPath = key.substring(0, key.lastIndexOf('/'));
		Logger.recordOutput(key + " (" + signal.getUnits() + ")", signal.getValueAsDouble());
		Logger.recordOutput(
			parentPath + "/SignalStatus/" + leafName, signal.getStatus().toString());
	}

	/**
	 * Current fused field pose.
	 * @return the estimator's current field-relative pose
	 */
	public Pose2d getPose() {
		return getState().Pose;
	}

	/**
	 * Field-aligned yaw plus Pigeon roll/pitch for Limelight MegaTag2 input.
	 * @return estimator heading with measured roll and pitch
	 */
	public Rotation3d getRobotRotation3d() {
		Rotation3d pigeonRotation = getPigeon().getRotation3d();
		// resetPose changes estimator heading, not necessarily the Pigeon's raw yaw.
		return new Rotation3d(pigeonRotation.getX(), pigeonRotation.getY(),
			getPose().getRotation().getRadians());
	}

	/**
	 * Current measured robot angular velocity.
	 * @return measured yaw rate in radians per second
	 */
	public double getAngularVelocityRadiansPerSecond() {
		return getState().Velocity.omega;
	}

	/**
	 * Maximum radius of the generated module locations from the robot center.
	 * @return distance from the robot center to the farthest module, in meters
	 */
	public double getMaximumModuleRadiusMeters() {
		double maxRadius = 0.0;
		for (Translation2d location : getModuleLocations()) {
			maxRadius = Math.max(maxRadius, location.getNorm());
		}
		return maxRadius;
	}

	/**
	 * Keep alliance-relative forward synchronized only while disabled. Missing alliance data
	 * leaves the explicit blue-forward default in place, avoiding a perspective jump while enabled.
	 */
	public void updateOperatorPerspective() {
		if (!RobotState.isDisabled()) {
			return;
		}
		MatchState.getAlliance().ifPresent(this::setOperatorForwardDirection);
	}

	/**
	 * Replace the estimator's field pose with a trusted vision fix so odometry continues from it.
	 * @param visionRobotPoseMeters field-relative pose measured by the camera
	 * @throws IllegalArgumentException when the pose is null or contains a nonfinite value
	 */
	public void seedPoseFromVision(Pose2d visionRobotPoseMeters) {
		if (visionRobotPoseMeters == null
			|| !Double.isFinite(visionRobotPoseMeters.getX())
			|| !Double.isFinite(visionRobotPoseMeters.getY())
			|| !Double.isFinite(visionRobotPoseMeters.getRotation().getRadians())) {
			throw new IllegalArgumentException("Vision seed pose must be finite");
		}
		resetPose(visionRobotPoseMeters);
		Logger.recordOutput(SEEDED_POSE_LOG_KEY, visionRobotPoseMeters);
	}

	/**
	 * Phoenix stores drivetrain measurements on its own clock; translate FPGA timestamps
	 * provided by Limelight to the current Phoenix time base exactly once here.
	 */
	@Override
	public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
		super.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds);
	}

	@Override
	public void addVisionMeasurement(
		Pose2d visionRobotPoseMeters,
		double timestampSeconds,
		Matrix<N3, N1> visionMeasurementStdDevs) {
		super.addVisionMeasurement(
			visionRobotPoseMeters,
			timestampSeconds,
			visionMeasurementStdDevs);
	}

	/** Stop the desktop simulation notifier when shutting down the robot application. */
	@Override
	public void close() {
		if (simNotifier != null) {
			simNotifier.close();
			simNotifier = null;
		}
		super.close();
	}

	private void startSimulationThread() {
		lastSimTimeSeconds = Utils.getCurrentTimeSeconds();
		simNotifier = new Notifier(() -> {
			double currentTimeSeconds = Utils.getCurrentTimeSeconds();
			double deltaTimeSeconds = currentTimeSeconds - lastSimTimeSeconds;
			lastSimTimeSeconds = currentTimeSeconds;
			if (Double.isFinite(deltaTimeSeconds) && deltaTimeSeconds > 0.0) {
				updateSimState(deltaTimeSeconds, RobotController.getBatteryVoltage());
			}
		});
		simNotifier.setName("Phoenix Swerve Simulation");
		simNotifier.startPeriodic(SIM_LOOP_PERIOD_SECONDS);
	}
}
