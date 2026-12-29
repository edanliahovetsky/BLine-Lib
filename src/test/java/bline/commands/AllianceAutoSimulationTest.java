package bline.commands;

import bline.field.FlippingUtil;
import bline.field.FlippingUtil.FieldSymmetry;
import bline.following.DriveType;
import bline.following.FollowerSession;
import bline.path.DriveDirection;
import bline.path.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import static org.junit.jupiter.api.Assertions.*;

/** Drives a blue-authored path file to completion on each alliance through both command frameworks. */
class AllianceAutoSimulationTest {
    private static final String SCORE = """
        {"path_elements": {"field_center": [
          {"type": "waypoint", "translation_target": {"x_meters": 7.0, "y_meters": 2.0},
           "rotation_target": {"rotation_radians": %s, "profiled_rotation": true}},
          {"type": "event_trigger", "t_ratio": 0.5, "lib_key": "alliance-auto"},
          {"type": "rotation", "rotation_radians": 1.5708, "t_ratio": 0.5, "profiled_rotation": true},
          {"type": "translation", "x_meters": 4.0, "y_meters": 1.0},
          {"type": "waypoint", "translation_target": {"x_meters": 2.0, "y_meters": -1.5},
           "rotation_target": {"rotation_radians": 2.35619, "profiled_rotation": true}}
        ]}, "tank_drive_direction": "%s"}
        """;
    private static final Path.DefaultGlobalConstraints DEFAULTS =
        new Path.DefaultGlobalConstraints(3, 2.5, 360, 720, .05, 2, .3);

    private enum Framework { V2, V3 }
    private double time;

    @BeforeEach void setUp() {
        FollowerSession.setTimestampSupplier(() -> time);
        FollowPath.clearPendingEventTriggers();
        FollowPathV2.clearPendingEventTriggers();
    }

    @AfterEach void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        Scheduler.getDefault().cancelAll();
        FollowPath.clearPendingEventTriggers();
        FollowPathV2.clearPendingEventTriggers();
        FollowerSession.setTimestampSupplier(null);
        FlippingUtil.symmetryType = FieldSymmetry.kRotational;
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
    }

    private static Stream<Arguments> autos() {
        List<Arguments> autos = new ArrayList<>();
        for (Framework framework : Framework.values()) {
            for (FieldSymmetry symmetry : FieldSymmetry.values()) {
                for (DriveType drive : DriveType.values()) autos.add(Arguments.of(framework, symmetry, drive, DriveDirection.FORWARD));
                autos.add(Arguments.of(framework, symmetry, DriveType.TANK, DriveDirection.BACKWARD));
            }
        }
        return autos.stream();
    }

    @ParameterizedTest(name = "{0} {1} {2} {3}")
    @MethodSource("autos")
    void redAndBlueRobotsEndWhereTheyShould(Framework framework, FieldSymmetry symmetry, DriveType drive, DriveDirection direction) {
        FlippingUtil.symmetryType = symmetry;
        Run blue = drive(framework, drive, direction, AllianceStationID.BLUE_2);
        Run red = drive(framework, drive, direction, AllianceStationID.RED_2);

        assertAt(blue.end(), 2, -1.5, 135);
        if (symmetry == FieldSymmetry.kRotational) assertAt(red.end(), -2, 1.5, -45);
        else assertAt(red.end(), -2, -1.5, 45);
        assertEquals(1, blue.events);
        assertEquals(1, red.events);

        double side = symmetry == FieldSymmetry.kRotational ? -1 : 1;
        double meters = drive == DriveType.TANK ? 1e-3 : 1e-9;
        double degrees = drive == DriveType.TANK ? .1 : 1e-9;
        assertEquals(blue.poses.size(), red.poses.size());
        for (int i = 0; i < blue.poses.size(); i++) {
            Pose2d expected = blue.poses.get(i);
            Pose2d actual = red.poses.get(i);
            assertEquals(-expected.getX(), actual.getX(), meters);
            assertEquals(side * expected.getY(), actual.getY(), meters);
            Rotation2d heading = symmetry == FieldSymmetry.kRotational
                ? expected.getRotation().plus(Rotation2d.PI) : Rotation2d.PI.minus(expected.getRotation());
            assertEquals(0, heading.minus(actual.getRotation()).getDegrees(), degrees);
        }
    }

    @ParameterizedTest
    @EnumSource(value = AllianceStationID.class, names = {"BLUE_2", "RED_2"})
    void resettingToAStartWithoutAHeadingDrivesTheRealRobotAlongThePath(AllianceStationID station) {
        boolean red = station == AllianceStationID.RED_2;
        Pose2d real = awayFromOwnWall(red);
        Path path = translationsOnly();
        Pose2d reset = path.copy().setFlipped(red).getAuthoredStartPose().orElseThrow();
        assertEquals(reset, path.copy().setFlipped(red).getStartPose());
        Run run = new Run();
        run.reset(reset);
        follow(run, path, red, false);
        assertRealRobotEndsAt(red ? -3 : 3, red ? -2 : 2, real, reset, run.end());
    }

    @ParameterizedTest
    @CsvSource({"BLUE_2, 180, true", "BLUE_2, 0, false", "RED_2, 0, true", "RED_2, 180, false"})
    void poseResetTrustsTheGyroWhenThePathHasNoStartHeading(AllianceStationID station, double gyroDegrees, boolean reachesTheEnd) {
        boolean red = station == AllianceStationID.RED_2;
        Pose2d real = awayFromOwnWall(red);
        Path path = translationsOnly();
        Rotation2d gyro = Rotation2d.fromDegrees(gyroDegrees);
        Run run = new Run();
        run.reset(new Pose2d(0, 0, gyro));
        follow(run, path, red, true);
        double end = reachesTheEnd ? 3 : 11;
        Pose2d reset = new Pose2d(real.getTranslation(), gyro);
        assertRealRobotEndsAt(red ? -end : end, red ? -2 : 2, real, reset, run.end());
    }

    private static Pose2d awayFromOwnWall(boolean red) {
        return red ? new Pose2d(-7, -2, Rotation2d.ZERO) : new Pose2d(7, 2, Rotation2d.PI);
    }

    private static Path translationsOnly() {
        return new Path(List.of(new Path.TranslationTarget(7, 2), new Path.TranslationTarget(3, 2)), null, DEFAULTS);
    }

    private void follow(Run run, Path path, boolean red, boolean resetPose) {
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler scheduler = CommandScheduler.getInstance();
        FollowPathV2 command = new FollowPathV2.Builder(DriveType.SWERVE, new Subsystem() {}, run::pose, run::reset, run::velocity,
            run::accept, pid(3), pid(4), pid(1)).withShouldFlip(() -> red).build(path);
        if (resetPose) command = command.withPoseReset();
        FollowPathV2 scheduled = command;
        scheduler.schedule(scheduled);
        finish(run, scheduler::run, () -> scheduler.isScheduled(scheduled));
    }

    private static void assertRealRobotEndsAt(double x, double y, Pose2d realStart, Pose2d believedStart, Pose2d believedEnd) {
        Pose2d realEnd = realStart.plus(new Transform2d(believedStart, believedEnd));
        assertEquals(x, realEnd.getX(), .06);
        assertEquals(y, realEnd.getY(), .06);
    }

    private Run drive(Framework framework, DriveType type, DriveDirection direction, AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        double startHeading = direction == DriveDirection.BACKWARD ? 0 : 3.14159;
        Path path = Path.fromJson(SCORE.formatted(startHeading, direction == DriveDirection.BACKWARD ? "backward" : "forward"), DEFAULTS);
        Run run = new Run();
        if (framework == Framework.V3) {
            FollowPath.registerEventTrigger("alliance-auto", () -> run.events++);
            Scheduler scheduler = Scheduler.getDefault();
            FollowPath command = new FollowPath.Builder(type, new Mechanism() {}, run::pose, run::reset, run::velocity, run::accept,
                pid(3), pid(4), pid(1)).withDefaultShouldFlip().build(path).withPoseReset();
            scheduler.schedule(command);
            finish(run, scheduler::run, () -> scheduler.isScheduledOrRunning(command));
        } else {
            FollowPathV2.registerEventTrigger("alliance-auto", () -> run.events++);
            CommandScheduler scheduler = CommandScheduler.getInstance();
            FollowPathV2 command = new FollowPathV2.Builder(type, new Subsystem() {}, run::pose, run::reset, run::velocity, run::accept,
                pid(3), pid(4), pid(1)).withDefaultShouldFlip().build(path).withPoseReset();
            scheduler.schedule(command);
            finish(run, scheduler::run, () -> scheduler.isScheduled(command));
        }
        return run;
    }

    private void finish(Run run, Runnable cycle, java.util.function.BooleanSupplier running) {
        for (int i = 0; i < 1000 && running.getAsBoolean(); i++) {
            time += .02;
            cycle.run();
            run.integrate();
        }
        assertFalse(running.getAsBoolean(), "The auto must finish within 20 seconds");
        assertEquals(0, run.velocity.vx, 1e-9);
        assertEquals(0, run.velocity.omega, 1e-9);
    }

    private static PIDController pid(double gain) { return new PIDController(gain, 0, 0); }

    private static void assertAt(Pose2d pose, double x, double y, double headingDegrees) {
        assertEquals(x, pose.getX(), .06);
        assertEquals(y, pose.getY(), .06);
        assertEquals(0, pose.getRotation().minus(Rotation2d.fromDegrees(headingDegrees)).getDegrees(), 2.5);
    }

    private static final class Run {
        private Pose2d pose = Pose2d.ZERO;
        private ChassisVelocities velocity = new ChassisVelocities();
        private final List<Pose2d> poses = new ArrayList<>();
        private int events;

        private Pose2d pose() { return pose; }
        private void reset(Pose2d value) { pose = value; }
        private ChassisVelocities velocity() { return velocity; }
        private void accept(ChassisVelocities value) { velocity = value; }
        private Pose2d end() { return poses.getLast(); }
        private void integrate() {
            pose = pose.plus(new Twist2d(velocity.vx * .02, velocity.vy * .02, velocity.omega * .02).exp());
            poses.add(pose);
        }
    }
}
