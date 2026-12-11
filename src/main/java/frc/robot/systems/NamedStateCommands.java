package frc.robot.systems;

import java.util.Objects;

import com.pathplanner.lib.auto.NamedCommands;

/**
 * Registers one PathPlanner named command for every state of one FSM.
 * The command name is {@code <prefix>/<STATE_NAME>}, using the enum constant name. Add a
 * state to the enum and the auto command exists after the next boot; no per-state line.
 */
public final class NamedStateCommands {
	private NamedStateCommands() { }

	/**
	 * Register a named command for every enum constant of one mechanism.
	 * @param prefix command name before the slash, usually the mechanism name
	 * @param mechanism system whose state each command sets
	 * @param stateType enum class that lists the states
	 * @param <S> state enum type
	 * @throws IllegalArgumentException when the prefix is blank or contains a slash, or when
	 *     stateType is not an enum class
	 */
	public static <S extends Enum<S>> void register(
		String prefix, FSMSystem<S> mechanism, Class<S> stateType) {
		Objects.requireNonNull(prefix, "prefix");
		Objects.requireNonNull(mechanism, "mechanism");
		Objects.requireNonNull(stateType, "stateType");
		if (prefix.isBlank() || prefix.contains("/")) {
			throw new IllegalArgumentException("Prefix must be nonblank and contain no slash");
		}
		S[] states = stateType.getEnumConstants();
		if (states == null) {
			throw new IllegalArgumentException(stateType.getName() + " is not an enum class");
		}
		for (S state : states) {
			NamedCommands.registerCommand(
				prefix + "/" + state.name(), mechanism.setStateCommand(state));
		}
	}
}
