package frc.robot.motors;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;

import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import frc.robot.Robot;

/**
 * Spark max wrapper class, using SparkMaxSim.
 */
public class SparkMaxWrapper extends SparkMax implements LoggedMotor {

	// Components
	private final DCMotor configs;
	private final SparkMaxSim motorSim;

	private double targetVelocity = 0;

	/**
	 * Constructor for CAN ID and motor type.
	 * @param canPort CAN bus and network used to identify the motor
	 * @param deviceId the CAN ID of the motor
	 * @param type the type of motor
	 */
	public SparkMaxWrapper(CANPort canPort, int deviceId, MotorType type) {
		// Initialize motor
		super(canPort, deviceId, type);
		init();

		// only allow brushless motors
		// this can be safely removed if neccesary
		if (type != MotorType.kBrushless) {
			throw new IllegalArgumentException("Only brushless motors are supported");
		}

		// Create sim instance
		configs = MotorConstants.DEFAULT_SPARK_CONFIG;
		motorSim = new SparkMaxSim(this, configs);
	}

	/**
	 * Constructor for CAN ID, motor type and an instance of DCMotor.
	 * @param canPort CAN bus and network used to identify the motor
	 * @param deviceId the CAN ID of the motor
	 * @param type the type of motor
	 * @param motorConfigs the instance of DCMotor to use for sim calculations
	 */
	public SparkMaxWrapper(
		CANPort canPort, int deviceId, MotorType type, DCMotor motorConfigs) {
		// Initialize motor
		super(canPort, deviceId, type);
		init();

		// Create sim instance
		configs = motorConfigs;
		motorSim = new SparkMaxSim(this, configs);
	}

	@Override
	public void updateSimState() {
		// Update sim instance
		motorSim.iterate(RadiansPerSecond.of(targetVelocity));
	}

	@Override
	public void setThrottle(double speed) {
		// Set real motor speed
		super.setThrottle(speed);

		// Add speed to buffer for sim
		this.targetVelocity = speed * configs.freeSpeed;
	}

	@Override
	public String getIdentifier() {
		return Integer.toString(this.getDeviceId());
	}

	@Override
	public double getLoggedPosition() {
		// Sim motor
		if (Robot.isSimulation()) {
			return motorSim.getState().position();
		}

		// Real motor
		return this.getEncoder().getPosition().get();
	}

	@Override
	public double getLoggedVelocity() {
		// Sim motor
		if (Robot.isSimulation()) {
			return motorSim.getState().velocity();
		}

		// Real motor
		return this.getEncoder().getVelocity().get();
	}

	@Override
	public double getLoggedSetpoint() {
		// Duty cycle on hardware, the simulated setpoint in simulation.
		return Robot.isSimulation()
			? motorSim.getState().setpoint() : this.getAppliedOutput().get();
	}

	@Override
	public double getLoggedVoltage() {
		return Robot.isSimulation()
			? motorSim.getState().busVoltage()
			: this.getAppliedOutput().get() * this.getBusVoltage().get();
	}

	@Override
	public double getLoggedCurrent() {
		return Robot.isSimulation()
			? motorSim.getState().outputCurrent() : this.getOutputCurrent().get();
	}

}
