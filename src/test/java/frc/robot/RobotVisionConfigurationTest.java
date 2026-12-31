package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

import frc.robot.constants.RobotIntegrationConstants;

class RobotVisionConfigurationTest {
	@Test
	void limelightVisionIsEnabledForThisRobot() {
		assertTrue(RobotIntegrationConstants.ENABLE_LIMELIGHT_VISION);
	}

	@Test
	void disabledVisionDoesNotInvokeFactory() {
		AtomicInteger factoryCalls = new AtomicInteger();

		assertNull(Robot.createVisionIfEnabled(false, () -> {
			factoryCalls.incrementAndGet();
			return null;
		}));
		assertEquals(0, factoryCalls.get());
	}
}
