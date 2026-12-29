package bline.field;

import bline.commands.FollowPathV2;
import bline.field.FlippingUtil.FieldSymmetry;
import bline.following.DriveType;
import bline.following.FollowerSession;
import bline.path.DriveDirection;
import bline.path.Path;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import static org.junit.jupiter.api.Assertions.*;

/** Checks the coordinate rules shared with BLine Web, using the cases both repositories hold. */
class FieldCoordinatesContractTest {
    private static final JSONObject CASES = readCases();
    private static final double METERS = 1e-9;
    private static final double DEGREES = 1e-9;
    private static final Path.DefaultGlobalConstraints DEFAULTS =
        new Path.DefaultGlobalConstraints(4, 4, 720, 1440, .05, 2, .2);

    @AfterEach void restoreSymmetry() { FlippingUtil.symmetryType = FieldSymmetry.kRotational; }

    @ParameterizedTest(name = "{0}")
    @MethodSource("transforms")
    void valuesAndPathsFollowTheSharedTransforms(String name, JSONObject testCase) {
        Pose2d input = pose(object(testCase, "input"));
        ChassisVelocities velocity = velocity(object(testCase, "input_field_velocity"));
        for (var entry : Map.of(FieldSymmetry.kRotational, "rotational_flip", FieldSymmetry.kMirrored, "mirrored_flip").entrySet()) {
            FlippingUtil.symmetryType = entry.getKey();
            JSONObject expected = object(testCase, entry.getValue());
            assertPose(pose(expected), FlippingUtil.flipFieldPose(input), METERS, DEGREES);
            assertPose(pose(expected), only(waypoint(input).setFlipped(true)), METERS, DEGREES);
            assertVelocity(velocity(object(expected, "field_velocity")), FlippingUtil.flipFieldSpeeds(velocity));
            assertVelocity(velocity, FlippingUtil.flipFieldSpeeds(FlippingUtil.flipFieldSpeeds(velocity)));
        }
        Pose2d mirrored = pose(object(testCase, "width_mirror"));
        assertPose(mirrored, FlippingUtil.mirrorFieldPose(input), METERS, DEGREES);
        assertPose(mirrored, only(waypoint(input).setMirrored(true)), METERS, DEGREES);
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("alliancePairs")
    void flippingABlueTagLandsOnTheMatchingRedTag(String name, JSONObject testCase) {
        FlippingUtil.symmetryType = symmetry(testCase);
        assertPose(pose(object(testCase, "red")), only(waypoint(pose(object(testCase, "blue"))).setFlipped(true)), .02, .1);
    }

    @ParameterizedTest
    @EnumSource(FieldSymmetry.class)
    void everyStoredElementFlipsAndEverythingElseIsPreserved(FieldSymmetry symmetry) {
        FlippingUtil.symmetryType = symmetry;
        Path source = convertedPath();
        Path flipped = source.copy().setFlipped(true);
        double side = symmetry == FieldSymmetry.kRotational ? -1 : 1;

        var start = (Path.Waypoint) flipped.getPathElements().get(0);
        assertPose(new Pose2d(-7, side * 2, Rotation2d.ZERO), pose(start), 1e-4, .01);
        var rotation = (Path.RotationTarget) flipped.getPathElements().get(1);
        assertEquals(symmetry == FieldSymmetry.kRotational ? 90 : -90, rotation.rotation().getDegrees(), .01);
        var end = (Path.TranslationTarget) flipped.getPathElements().get(3);
        assertEquals(-4, end.translation().getX(), 1e-4);
        assertEquals(side, end.translation().getY(), 1e-4);

        assertEquals(source.getPathElements().get(2), flipped.getPathElements().get(2));
        assertEquals(.2, start.translationTarget().intermediateHandoffRadiusMeters().orElseThrow());
        assertEquals(.3, end.intermediateHandoffRadiusMeters().orElseThrow());
        assertEquals(.5, rotation.t_ratio());
        assertTrue(rotation.profiledRotation());
        assertEquals(DriveDirection.BACKWARD, flipped.getTankDriveDirection());
        assertEquals(source.getPathConstraints().getMaxVelocityMetersPerSec(), flipped.getPathConstraints().getMaxVelocityMetersPerSec());
    }

    @ParameterizedTest
    @EnumSource(FieldSymmetry.class)
    void everyTransformIsItsOwnInverseAndTheyCombineInEitherOrder(FieldSymmetry symmetry) {
        FlippingUtil.symmetryType = symmetry;
        Pose2d pose = new Pose2d(3.25, -1.75, Rotation2d.fromDegrees(-120));
        assertPose(pose, FlippingUtil.flipFieldPose(FlippingUtil.flipFieldPose(pose)), METERS, DEGREES);
        assertPose(pose, FlippingUtil.mirrorFieldPose(FlippingUtil.mirrorFieldPose(pose)), METERS, DEGREES);
        assertPose(pose, only(waypoint(pose).setFlipped(true).setMirrored(true).setFlipped(false).setMirrored(false)), METERS, DEGREES);
        assertPose(only(waypoint(pose).setFlipped(true).setMirrored(true)),
            only(waypoint(pose).setMirrored(true).setFlipped(true)), METERS, DEGREES);
    }

    @Test void aPathFlippedBeforeTheSymmetryWasConfiguredStillEndsUpRight() {
        Pose2d blue = new Pose2d(7, 2, Rotation2d.PI);
        Path early = waypoint(blue).setFlipped(true);
        FlippingUtil.symmetryType = FieldSymmetry.kMirrored;
        assertPose(blue, only(early.copy().setFlipped(false)), METERS, DEGREES);
        assertPose(new Pose2d(-7, 2, Rotation2d.ZERO), only(early.copy().setFlipped(true)), METERS, DEGREES);
    }

    @Test void aMissingSymmetryIsAnErrorRatherThanAnUnflippedPath() {
        FlippingUtil.symmetryType = null;
        Path path = waypoint(new Pose2d(7, 2, Rotation2d.PI));
        assertThrows(NullPointerException.class, () -> path.setFlipped(true));
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("pathFiles")
    void onlyFilesThatStateFieldCenterCoordinatesLoad(String name, JSONObject testCase) {
        String file = object(testCase, "file").toJSONString();
        if ((Boolean) testCase.get("load")) {
            assertEquals(2, Path.fromJson(file, DEFAULTS).getPathElements().size());
        } else {
            var error = assertThrows(IllegalArgumentException.class, () -> Path.fromJson(file, DEFAULTS));
            assertTrue(error.getMessage().contains("path_elements"), error.getMessage());
        }
    }

    @ParameterizedTest(name = "{0}")
    @MethodSource("halfTurns")
    void halfTurnsSweepTheExpectedWayOnBothAlliances(String name, JSONObject testCase) {
        JSONObject converted = object(testCase, "field_center");
        String file = """
            {"path_elements": {"field_center": [
              {"type": "waypoint", "translation_target": {"x_meters": 7.0, "y_meters": 2.0}, "rotation_target": {"rotation_radians": %s, "profiled_rotation": true}},
              {"type": "waypoint", "translation_target": {"x_meters": 3.0, "y_meters": 2.0}, "rotation_target": {"rotation_radians": %s, "profiled_rotation": true}}
            ]}}
            """.formatted(converted.get("start_radians"), converted.get("end_radians"));
        double turn = number(testCase, "turn_degrees");
        Path blue = Path.fromJson(file, DEFAULTS);
        assertEquals(turn, degreesTurned(blue), 5);
        for (FieldSymmetry symmetry : FieldSymmetry.values()) {
            FlippingUtil.symmetryType = symmetry;
            assertEquals(symmetry == FieldSymmetry.kRotational ? turn : -turn, degreesTurned(blue.copy().setFlipped(true)), 5);
        }
    }

    private static double degreesTurned(Path path) {
        double[] time = {0};
        double turned = 0;
        Pose2d[] pose = {Pose2d.ZERO};
        ChassisVelocities[] velocity = {new ChassisVelocities()};
        FollowerSession.setTimestampSupplier(() -> time[0]);
        try {
            FollowPathV2 command = new FollowPathV2.Builder(DriveType.SWERVE, new Subsystem() {}, () -> pose[0], value -> pose[0] = value,
                () -> velocity[0], value -> velocity[0] = value, new PIDController(3, 0, 0), new PIDController(4, 0, 0),
                new PIDController(1, 0, 0)).build(path).withPoseReset();
            command.initialize();
            while (!command.isFinished() && time[0] < 20) {
                time[0] += .02;
                command.execute();
                turned += velocity[0].omega * .02;
                pose[0] = pose[0].plus(new Twist2d(velocity[0].vx * .02, velocity[0].vy * .02, velocity[0].omega * .02).exp());
            }
            assertTrue(command.isFinished());
            command.end(false);
        } finally {
            FollowerSession.setTimestampSupplier(null);
        }
        return Math.toDegrees(turned);
    }

    @Test void aMirroredFieldNeedsTheSymmetrySetAndTheExtraMirrorRemovedTogether() {
        Path blue = waypoint(new Pose2d(7, 2, Rotation2d.PI));
        Pose2d right = new Pose2d(-7, 2, Rotation2d.ZERO);
        Pose2d wrong = new Pose2d(-7, -2, Rotation2d.ZERO);
        assertPose(right, only(blue.copy().setFlipped(true).setMirrored(true)), METERS, DEGREES);
        assertPose(wrong, only(blue.copy().setFlipped(true)), METERS, DEGREES);
        FlippingUtil.symmetryType = FieldSymmetry.kMirrored;
        assertPose(wrong, only(blue.copy().setFlipped(true).setMirrored(true)), METERS, DEGREES);
        assertPose(right, only(blue.copy().setFlipped(true)), METERS, DEGREES);
    }

    @Test void anOldFileIsRefusedWithBothWaysToFixItAndItsConvertedFormLoads() {
        String old = object(conversion(), "blue_corner_file").toJSONString();
        String message = assertThrows(IllegalArgumentException.class, () -> Path.fromJson(old, DEFAULTS)).getMessage();
        assertTrue(message.contains("open it in BLine Web and convert it"), message);
        assertTrue(message.contains("\"path_elements\": {\"field_center\": [...]}"), message);
        assertPose(new Pose2d(7, 2, Rotation2d.PI), pose((Path.Waypoint) convertedPath().getPathElements().getFirst()), 1e-4, .01);
    }

    private static Stream<Arguments> transforms() { return named("transforms"); }
    private static Stream<Arguments> alliancePairs() { return named("alliance_pairs"); }
    private static Stream<Arguments> halfTurns() {
        return Stream.concat(named("half_turns"), named("half_turns_with_one_edited_heading"));
    }
    private static Stream<Arguments> pathFiles() { return named("path_files"); }

    private static Stream<Arguments> named(String section) {
        List<Arguments> cases = new java.util.ArrayList<>();
        for (Object item : (JSONArray) CASES.get(section)) cases.add(Arguments.of(((JSONObject) item).get("name"), item));
        return cases.stream();
    }

    private static JSONObject conversion() { return (JSONObject) ((JSONArray) CASES.get("path_conversion")).getFirst(); }

    private static Path convertedPath() {
        return Path.fromJson(object(conversion(), "field_center_file").toJSONString(), DEFAULTS);
    }

    private static Path waypoint(Pose2d pose) { return new Path(List.of(new Path.Waypoint(pose)), null, DEFAULTS); }
    private static Pose2d only(Path path) { return pose((Path.Waypoint) path.getPathElements().getFirst()); }
    private static Pose2d pose(Path.Waypoint waypoint) {
        return new Pose2d(waypoint.translationTarget().translation(), waypoint.rotationTarget().rotation());
    }

    private static FieldSymmetry symmetry(JSONObject testCase) {
        return switch ((String) testCase.get("symmetry")) {
            case "rotational" -> FieldSymmetry.kRotational;
            case "mirrored" -> FieldSymmetry.kMirrored;
            default -> throw new IllegalArgumentException("Unknown symmetry " + testCase.get("symmetry"));
        };
    }

    private static Pose2d pose(JSONObject json) {
        return new Pose2d(number(json, "x_meters"), number(json, "y_meters"), Rotation2d.fromDegrees(number(json, "heading_degrees")));
    }

    private static ChassisVelocities velocity(JSONObject json) {
        return new ChassisVelocities(number(json, "vx_meters_per_sec"), number(json, "vy_meters_per_sec"),
            Math.toRadians(number(json, "omega_degrees_per_sec")));
    }

    private static JSONObject object(JSONObject json, String key) { return (JSONObject) json.get(key); }
    private static double number(JSONObject json, String key) { return ((Number) json.get(key)).doubleValue(); }

    private static void assertPose(Pose2d expected, Pose2d actual, double meters, double degrees) {
        assertEquals(expected.getX(), actual.getX(), meters);
        assertEquals(expected.getY(), actual.getY(), meters);
        assertEquals(0, expected.getRotation().minus(actual.getRotation()).getDegrees(), degrees);
    }

    private static void assertVelocity(ChassisVelocities expected, ChassisVelocities actual) {
        assertEquals(expected.vx, actual.vx, METERS);
        assertEquals(expected.vy, actual.vy, METERS);
        assertEquals(expected.omega, actual.omega, METERS);
    }

    private static JSONObject readCases() {
        var stream = FieldCoordinatesContractTest.class.getResourceAsStream("/field-coordinates/cases.json");
        try (var reader = new InputStreamReader(stream, StandardCharsets.UTF_8)) {
            return (JSONObject) new JSONParser().parse(reader);
        } catch (Exception e) {
            throw new IllegalStateException("Cannot read the shared field coordinate cases", e);
        }
    }
}
