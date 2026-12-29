package frc.robot.systems;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.NamedCommands;

import org.wpilib.hardware.hal.HAL;
import frc.robot.input.Input;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class NamedStateCommandsTest {
	@BeforeAll
	static void initializeHal() {
		assertTrue(HAL.initialize());
	}

	@AfterEach
	void cleanup() {
		NamedCommands.clearAll();
	}

	@Test
	void registersOneCommandPerState() {
		NamedStateCommands.register("Test", new TestFSM(), State.class);

		for (State state : State.values()) {
			assertNotNull(NamedCommands.getCommand("Test/" + state.name()),
				"Missing command for " + state);
		}
	}

	@Test
	void rejectsBlankPrefix() {
		assertThrows(IllegalArgumentException.class,
			() -> NamedStateCommands.register("  ", new TestFSM(), State.class));
	}

	private enum State { IDLE, RUN, STOP }

	private static class TestFSM extends FSMSystem<State> {
		TestFSM() {
			reset();
		}

		@Override
		public void reset() {
			setCurrentState(State.IDLE);
		}

		@Override
		public void update(Input input) { }

		@Override
		protected State nextState(Input input) {
			return getCurrentState();
		}
	}
}
