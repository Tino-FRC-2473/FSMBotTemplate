package frc.robot.systems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import java.util.function.UnaryOperator;
import frc.robot.constants.VisionConstants;
import frc.robot.imported.LimelightHelpers.PoseEstimate;
import frc.robot.imported.LimelightHelpers.RawFiducial;
import frc.robot.systems.VisionSystem.Config;
import frc.robot.systems.VisionSystem.FieldBounds;
import frc.robot.systems.VisionSystem.RejectionReason;

/** Unit tests for the vision processing system. */
class VisionSystemTest {
	private static final double NOW_SECONDS = 10.0;
	private static final Config GENERIC_CONFIG = Config.defaults("limelight-example", 0);

	@Test
	void acceptsFreshFinitePoseWhenNoFieldLayoutIsConfigured() {
		PoseEstimate estimate = estimate(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(20)), 9.9, 0.05);

		assertEquals(RejectionReason.NONE,
			VisionSystem.validateEstimate(estimate, NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void rejectsEstimateWithoutTags() {
		assertEquals(RejectionReason.NO_TAGS,
			VisionSystem.validateEstimate(new PoseEstimate(), NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void rejectsStaleEstimate() {
		PoseEstimate estimate = estimate(new Pose2d(2.0, 3.0, new Rotation2d()), 9.0, 0.05);

		assertEquals(RejectionReason.STALE,
			VisionSystem.validateEstimate(estimate, NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void fieldBoundsAreOptionalAndConfigurable() {
		PoseEstimate estimate = estimate(new Pose2d(30.0, 3.0, new Rotation2d()), 9.9, 0.05);
		Config boundedConfig = new Config(
			"another-limelight",
			2,
			false,
			new Transform3d(),
			0.5,
			0.05,
			0.2,
			6.0,
			new FieldBounds(0.0, 16.0, 0.0, 8.0),
			VisionConstants.MEGATAG2_STD_DEVS,
			UnaryOperator.identity());

		assertEquals(RejectionReason.NONE,
			VisionSystem.validateEstimate(estimate, NOW_SECONDS, GENERIC_CONFIG));
		assertEquals(RejectionReason.OUT_OF_FIELD,
			VisionSystem.validateEstimate(estimate, NOW_SECONDS, boundedConfig));
	}

	@Test
	void rejectsAmbiguousEstimate() {
		PoseEstimate estimate = estimate(new Pose2d(2.0, 3.0, new Rotation2d()), 9.9, 0.9);

		assertEquals(RejectionReason.HIGH_AMBIGUITY,
			VisionSystem.validateEstimate(estimate, NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void onlyProcessesEachFiniteTimestampOnce() {
		assertTrue(VisionSystem.isTimestampNew(9.9, Double.NEGATIVE_INFINITY));
		assertFalse(VisionSystem.isTimestampNew(9.9, 9.9));
		assertFalse(VisionSystem.isTimestampNew(9.8, 9.9));
		assertFalse(VisionSystem.isTimestampNew(Double.NaN, 9.9));
	}

	@Test
	void seedsFromMultipleTagsAtAnyAllowedDistance() {
		assertTrue(VisionSystem.isSeedQualitySufficient(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.05, 2, 5.5)));
	}

	@Test
	void seedsFromSingleTagInsideSeedDistance() {
		assertTrue(VisionSystem.isSeedQualitySufficient(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.05, 1, 2.5)));
	}

	@Test
	void doesNotSeedFromSingleTagOutsideSeedDistance() {
		assertFalse(VisionSystem.isSeedQualitySufficient(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.05, 1, 4.5)));
	}

	@Test
	void usesTagHeadingFromMultipleTagsAtAnyAllowedDistance() {
		assertTrue(VisionSystem.isHeadingMeasurementUsable(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.05, 2, 4.0),
			NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void usesTagHeadingFromSingleTagInsideSeedDistance() {
		assertTrue(VisionSystem.isHeadingMeasurementUsable(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.05, 1, 2.5),
			NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void ignoresTagHeadingFromSingleTagOutsideSeedDistance() {
		assertFalse(VisionSystem.isHeadingMeasurementUsable(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.05, 1, 4.5),
			NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void ignoresTagHeadingFromAmbiguousFrame() {
		assertFalse(VisionSystem.isHeadingMeasurementUsable(
			estimate(new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.9, 2, 1.0),
			NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void ignoresTagHeadingWithoutAnEstimate() {
		assertFalse(VisionSystem.isHeadingMeasurementUsable(
			null, NOW_SECONDS, GENERIC_CONFIG));
	}

	@Test
	void rejectionHappensBeforeAnySeedDecision() {
		// A frame that would qualify for seeding must still be rejected when validation fails.
		PoseEstimate ambiguous = estimate(
			new Pose2d(1.0, 1.0, new Rotation2d()), 9.9, 0.9, 2, 1.0);

		assertEquals(RejectionReason.HIGH_AMBIGUITY,
			VisionSystem.validateEstimate(ambiguous, NOW_SECONDS, GENERIC_CONFIG));
		assertTrue(VisionSystem.isSeedQualitySufficient(ambiguous));
	}

	private static PoseEstimate estimate(
		Pose2d pose, double timestamp, double ambiguity, int tagCount, double avgTagDist) {
		RawFiducial[] fiducials = new RawFiducial[tagCount];
		for (int index = 0; index < tagCount; index++) {
			fiducials[index] = new RawFiducial(
				index + 1, 0.0, 0.0, 1.0, avgTagDist, avgTagDist, ambiguity);
		}
		return new PoseEstimate(
			pose, timestamp, 30.0, tagCount, 0.0, avgTagDist, 1.0, fiducials, true);
	}

	private static PoseEstimate estimate(Pose2d pose, double timestamp, double ambiguity) {
		return new PoseEstimate(
			pose,
			timestamp,
			30.0,
			1,
			0.0,
			2.0,
			1.0,
			new RawFiducial[] {new RawFiducial(1, 0.0, 0.0, 1.0, 2.0, 2.0, ambiguity)},
			true);
	}
}
