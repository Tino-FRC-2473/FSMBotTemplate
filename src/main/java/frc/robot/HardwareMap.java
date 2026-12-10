package frc.robot;

import edu.wpi.first.wpilibj.DigitalInput;

/**
 * HardwareMap provides a centralized spot for constants related to the hardware
 * configuration of the robot.
 *
 * <p>Add each device ID here and read it from this class. The template ships no robot
 * hardware, so this file is empty apart from one example. The swerve drivetrain IDs are
 * not here: they stay in the generated TunerConstants file.
 */
public final class HardwareMap {
	// One example for you to copy. Change the name, the number, and the comment.
	// public static final int CAN_ID_EXAMPLE_MOTOR = 10; // replace with your device

	// Place jumper from DIO pin 9 to GND to indicate this is a test setup
	private static final int DIO_TEST_SETUP_CHANNEL = 9;
	private static DigitalInput testBoardPin;

	/**
	 * Check if the current RoboRIO is part of a test setup or real robot.
	 * @return true if the current setup is a test setup
	 */
	public static boolean isTestBoard() {
		// Created on first use so loading this class never opens a hardware channel.
		if (testBoardPin == null) {
			testBoardPin = new DigitalInput(DIO_TEST_SETUP_CHANNEL);
		}
		return !testBoardPin.get();
	}
}
