package frc.robot.input;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import frc.robot.input.InputTypes.AxialInput;
import frc.robot.input.InputTypes.ButtonInput;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class TeleopInputTest {
	@BeforeAll
	static void initializeHal() {
		assertTrue(HAL.initialize());
	}

	@BeforeEach
	void attachGamepad() {
		DriverStationSim.resetData();
		DriverStationSim.setDsAttached(true);
		DriverStationSim.setJoystickIsGamepad(0, true);
		DriverStationSim.setJoystickAxesMaximumIndex(0, 6);
		DriverStationSim.setJoystickButtonsMaximumIndex(0, 7);
		DriverStationSim.setJoystickButtonsAvailable(0, 0x7fL);
		DriverStationSim.notifyNewData();
		DriverStationBackend.refreshData();
	}

	@AfterEach
	void detachGamepad() {
		DriverStationSim.resetData();
		DriverStationSim.setDsAttached(false);
		DriverStationSim.notifyNewData();
		DriverStationBackend.refreshData();
	}

	@Test
	void samplesDriverStationGamepadAxesAndStartButtonIntoOneSnapshot() {
		DriverStationSim.setJoystickAxis(0, 0, 0.6);
		DriverStationSim.setJoystickAxis(0, 1, -0.7);
		DriverStationSim.setJoystickAxis(0, 2, 0.8);
		DriverStationSim.notifyNewData();
		DriverStationBackend.refreshData();

		TeleopInput input = new TeleopInput();
		Input snapshot = input.synchronize();
		assertTrue(snapshot.isDriverControllerConnected());
		assertEquals(0.7, snapshot.getAxisValue(AxialInput.DRIVETRAIN_DRIVE_X), 1e-6);
		assertEquals(-0.6, snapshot.getAxisValue(AxialInput.DRIVETRAIN_DRIVE_Y), 1e-6);
		assertEquals(-0.8, snapshot.getAxisValue(AxialInput.DRIVETRAIN_ROTATE), 1e-6);
		assertFalse(snapshot.getButtonPressed(ButtonInput.DRIVETRAIN_RESEED));

		DriverStationSim.setJoystickButton(0, 6, true);
		DriverStationSim.notifyNewData();
		DriverStationBackend.refreshData();
		assertTrue(input.poll().getButtonPressed(ButtonInput.DRIVETRAIN_RESEED));
	}
}
