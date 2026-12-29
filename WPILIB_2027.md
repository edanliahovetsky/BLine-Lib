# BLine-Lib 2027 beta

BLine **2027.0.0-beta.3** targets **WPILib 2027.0.0-alpha-7 and Java 25**.
The stable WPILib 2026 release
remains on [`main`](https://github.com/edanliahovetsky/BLine-Lib).
Later WPILib alphas require validation before being called supported.

## Installation

In a WPILib 2027.0.0-alpha-7 Java project, use **WPILib: Manage Vendor
Libraries → Install new libraries (online)** with:

```text
https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/wpilib-2027/BLine-Lib-2027.json
```

The command-line equivalent from the robot project is:

```bash
./gradlew vendordep --url=https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/wpilib-2027/BLine-Lib-2027.json
./gradlew build
```

Use `gradlew.bat` on Windows. Remove an older `BLine-Lib.json` first so the
project has only one BLine vendordep. The beta resolves
`com.github.edanliahovetsky:BLine-Lib:v2027.0.0-beta.3` from JitPack and includes
binary, sources, and Javadoc jars. Select the command framework in your robot
project; BLine does not install Commands v2 or v3 for you.

Use the [2027 beta editor](https://web-beta.bline-web.pages.dev/) with this
library. The package migration is listed under [Imports and internal structure](#imports-and-internal-structure).
This guide and the packaged Javadoc describe the beta; the hosted Javadoc
remains the stable WPILib 2026 reference.

## Robot setup

The year-specific `BLine-Lib-2027.json` describes one Java artifact containing
both adapters. Your robot project supplies its chosen command framework;
BLine's published dependencies do not install either framework for you.

| Robot project | Builder | Drive requirement | Scheduler |
| --- | --- | --- | --- |
| Commands v3 | `FollowPath.Builder` | `Mechanism` | `Scheduler.getDefault()` |
| Commands v2 | `FollowPathV2.Builder` | `Subsystem` | `CommandScheduler.getInstance()` |

Both constructors require, in order:

```java
import bline.commands.FollowPath;
import bline.following.DriveType;
import bline.path.Path;

var paths = new FollowPath.Builder(
    DriveType.TANK, drive,
    drive::getPose, drive::resetPose,
    drive::getMeasuredRobotRelativeVelocity, drive::driveRobotRelative,
    translationPID, rotationPID, crossTrackPID
).withDefaultShouldFlip();

var auto = paths.build(new Path("score")).withPoseReset();
```

Use `DriveType.SWERVE`, `MECANUM`, or `TANK` for the actual robot. The path
file does not select the robot's drivetrain. The callbacks use WPILib's
`Pose2d` and `ChassisVelocities`, with **robot-relative m/s and rad/s** for
velocity feedback and output. Your drivetrain still applies its kinematics,
wheel/module control and wheel-speed saturation.

Translation and cross-track PIDs take metres and produce m/s; the heading PID
takes radians and produces rad/s. BLine resets all three controllers at every
execution and applies the path's endpoint tolerances. Controller gains,
integral settings and period remain under team control. Configure continuous
heading behavior through the follower; it enables the controller's wrapped
input. Use distinct controllers for drivetrains that can run concurrently.
No track width is required by BLine's chassis limiter. Tank kinematics still
need track width in your robot code.

For a TimedRobot v3 project, call `Scheduler.getDefault().run()` from
`robotPeriodic()`, schedule `auto` in `autonomousInit()`, and cancel the
appropriate commands when autonomous ends. V2 uses its `CommandScheduler`
equivalents. OpModeRobot projects use WPILib's op-mode lifecycle and scheduler.
Use the same scheduler consistently for followers and their registered events.

A v3 sequence can await each path without retaining its drive requirement:

```java
var auto = Command.noRequirements(co -> {
    co.await(paths.build(pathA).withPoseReset());
    co.await(paths.build(pathB));
}).named("Collect and score");
Scheduler.getDefault().schedule(auto);
```

V2 retains `BLineCommandsV2.sequence(...)` and its other proxy composition
helpers. Use `org.wpilib.command3` or `org.wpilib.command2` imports for the
selected framework, and `org.wpilib` imports for WPILib 2027 types.

### OpModeRobot projects

At startup, `OpModeRobot` finds annotated op modes by loading every classpath
class whose name starts with the robot class's package, such as `frc.robot`.
Releases through 2027.0.0-beta.2 placed BLine under `frc.robot.lib.BLine`, so
that scan also loaded the command adapter for the framework your project does
not use. That adapter cannot load, and the robot crashed with
`NoClassDefFoundError` for `org/wpilib/command3/Command` (Commands v2 projects)
or `org/wpilib/command2/Subsystem` (Commands v3 projects). BLine now lives under
`bline`, outside the scan. After updating, remove any `runtimeOnly` dependency
on the other command framework that was added to work around the crash.
TimedRobot projects were not affected.

## Field coordinates

**This section applies to BLine 2027.0.0-beta.4 and later. Don't convert anything for
beta.3, which still uses the old coordinates.**

WPILib 2027.1-1 beta moved the field origin. BLine uses the new coordinates
everywhere: paths, poses, pose resets, flips and logged geometry.

| | WPILib 2026 through 2027 Alpha 8 | WPILib 2027.1-1 beta and later |
| --- | --- | --- |
| Origin | Blue corner | **Center of the field** |
| +X | Toward the red wall | **Toward the blue wall** |
| Heading 0 | Facing the red wall | **Facing the blue wall** |

To convert an old position, use `x' = length / 2 - x`, `y' = width / 2 - y` and
`heading' = heading + 180°`, with the size of the field it was drawn on. On the
2026 field (16.54 x 8.07 m), an old blue start of (1.27, 2.035) at 0° is now
(7.00, 2.00) at 180°.

### Moving an existing robot project

1. **Path files.** Path files now say which coordinates they use:

   ```json
   "path_elements": { "field_center": [ ... ] }
   ```

   A file with a plain `"path_elements": [ ... ]` is refused when the robot code
   loads it, because BLine can't tell which coordinates it holds. If it's an old
   file, open it in BLine Web and convert it. If you already converted its numbers
   by hand, wrap the array as shown and leave the numbers alone.

   Hand-converted 180° turns can go the wrong way. If you still have the original
   file, let BLine Web convert that instead. If not, check those turns on both
   alliances, or add a rotation target partway through to set the direction. Don't
   round the converted headings, because that can reverse the turn.

   Don't open new path files in BLine-GUI, or in BLine Web v1.0.0 or earlier. They
   show the path as empty, and saving can then erase it.
2. **Paths and poses written in Java.** Convert these yourself, including headings
   you pass to `getStartPose(...)` and `getAuthoredStartPose(...)`. BLine can't
   detect old numbers in code.
3. **Gyro heading.** A robot facing the red wall is now at 180°, not 0°. If your code
   zeroes the gyro there, set the pose heading to 180° instead. A red robot facing
   the blue wall is at 0°. This matters most for a path that starts with a
   translation: `withPoseReset()` keeps the heading your robot already reports, so if
   that's off by 180° the robot drives backward.
4. **Starts with no heading.** `getStartPose()` and `getAuthoredStartPose()` now
   assume the robot faces away from its own alliance wall: 180° for blue, 0° for a
   flipped path. They used to assume a robot facing the red wall on both alliances.
   If yours starts any other way, including a tank that starts facing its own wall
   and drives backward, start the path with a waypoint.
5. **`FlippingUtil.fieldSizeX` and `fieldSizeY` are gone.** Delete code that sets
   them. Flipping no longer depends on the size of the field.
6. **Mirrored fields.** `setFlipped`, `withShouldFlip` and `withDefaultShouldFlip`
   now follow `FlippingUtil.symmetryType`. They used to do a half turn on every
   field. If you added `withShouldMirror` to make red work on a mirrored field, make
   these two changes together: set `FlippingUtil.symmetryType` to `kMirrored`, and
   remove `withShouldMirror`. Making only one sends red to the wrong side.
7. **Commands v3 while disabled.** WPILib no longer runs a command on a mechanism
   while the robot is disabled, unless that mechanism overrides
   `controllableDuringDisabled()`. Enable the robot before testing a path.

### Alliance flipping

Author every path for the blue alliance. Set the symmetry once, in the robot
constructor, if the field isn't rotational:

```java
FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kMirrored;
```

| Blue start (7, 2) facing red, 180° | Red start |
| --- | --- |
| `kRotational` (default) | (-7, -2) at 0° |
| `kMirrored` | (-7, 2) at 0° |

For an exact 180° turn written in Java, both directions are equally short, so red
may not turn the matching way, especially on a mirrored field. With profiled
rotation off, a tiny gyro error can also change the direction of any 180° turn. The
robot still ends at the right heading. To choose the direction, add a rotation
target partway through the turn.

The 2027 field's symmetry is announced at Kickoff. Check it before you trust a red
auto.

## Execution options and mutable paths

A builder holds robot wiring and an optional shared flip policy. `build(path)`
returns a new command. `withPoseReset()`, `withShouldFlip(BooleanSupplier)`,
`withShouldMirror(BooleanSupplier)` and `withTankDriveDirection(...)` modify
only that command; they do not configure the builder or subsequent commands.
Capture their fluent return values, as required by WPILib's command checker.

Every execution validates and copies the current source `Path`, samples its
transform policies once, resets pose when requested and eligible, then captures
the measured starting pose. Editing the source affects the next run, never an
active run. Files are not reread automatically.

`path.setFlipped(boolean)` and `path.setMirrored(boolean)` express desired
states and are idempotent. `isFlipped()` and `isMirrored()` report those states.
Use these instead of repeated geometric toggles.

A path may contain one translation-bearing destination or begin with a rotation
or event. BLine supplies the measured starting pose for that execution. With no
authored start, `withPoseReset()` warns once and skips reset. The editor's grey
preview-start robot supplies an equivalent movable start for its ideal preview;
it is private editor metadata and is not an authored robot-path element.

Prefer `withPoseReset()`, which resets to the flipped start on red. To reset the pose
yourself, flip the path first. A builder that flips works on its own copy, so your
`path` stays on the blue side:

```java
path.copy().setFlipped(isRed).getAuthoredStartPose().ifPresent(drive::resetPose);
```

`getAuthoredStartPose()` returns empty for a current-pose start; `getStartPose()` throws in that case.
For a translation-only start, beta.4 and later assume the robot faces away from its own
alliance wall; beta.3 uses a heading of 0°. The overload taking a `Rotation2d` uses the heading you pass instead, such as
the one your robot measures. A starting waypoint supplies its own heading. For module
preorientation without an authored start, pass `drive::getPose` to
`getInitialModuleDirection(...)`.

Load JSON with `new Path("score")`, `new Path(projectDirectory, "score")`, or
`Path.fromJson(json, defaults)`. Structural file errors name the file and
relevant element/field. Executable validity is checked again when following,
so programmatic edits are included. The former `JsonUtils` and resolved constraint records
are internal; use `Path` APIs for loading/editing. Missing optional constraints retain
their defaults; present malformed values report the constraint and field. Rejected
loads leave shared project defaults unchanged.

`path.isValid()` checks the current elements and resolved constraints using the
execution validation, without logging or changing the path. Construction and
editing remain permissive. `reorderElements(...)` requires each existing index
exactly once and rejects invalid orders without changing the path.

## Reusable constraint presets

`inRange(start, end)` copies a preset into an inclusive ordinal range;
`PathConstraints.combine(...)` combines copies in first-match precedence order:

```java
var intake = new Path.PathConstraints()
    .setMaxVelocityMetersPerSec(1.5)
    .setMaxAccelerationMetersPerSec2(2.0);
var cruise = new Path.PathConstraints().setMaxVelocityMetersPerSec(4.0);
path.setPathConstraints(Path.PathConstraints.combine(intake.inRange(1, 3), cruise));
```

Here translation ordinals 1-3 use intake limits; elsewhere the speed is 4 m/s
and acceleration inherits the project default. Neither preset is modified.
Ordinals are zero-based: translation limits count waypoints/translation targets;
angular limits count waypoints/rotation targets. Events and the measured ghost
start add no ordinal. Existing ranges are intersected, not shifted. Minimum
speeds participate too; end tolerances stay path-wide with the first supplied
value winning. The helper Javadocs include overlap and preset-reuse examples.

## Handoffs and endpoints

`HandoffMode.RADIUS` uses distance to the target. `HandoffMode.PROGRESS` uses
projection along the incoming segment; crossing its threshold does not require
staying within the displayed gate's lateral endpoints. In either mode the
handoff distance is measured in metres.

Resolution is **element → path → project default → Radius**:

```java
var target = new Path.TranslationTarget(3, 2)
    .withHandoffMode(HandoffMode.PROGRESS)
    .withHandoffDistanceMeters(.3);
path.setHandoffMode(HandoffMode.PROGRESS); // Optional path default
path.clearHandoffMode();                 // Inherit project default
Path.setDefaultHandoffMode(HandoffMode.RADIUS);
```

JSON stores `handoff_mode` on the path or translation target and
`default_handoff_mode` in project kinematic constraints. Values are `radius`
and `progress`. Existing `intermediate_handoff_radius_meters` distance keys
remain supported in both modes. Shared project defaults remain shared; each
execution resolves them once. Loading a path from another project installs its
configuration for subsequent runs. Reading defaults alone has no side effects:

```java
var defaults = Path.loadProjectDefaults(autosDirectory);
Path.setProjectDefaults(defaults); // Apply constraints and handoff mode together
```

`ProjectDefaults` is immutable and contains `constraints()` and `handoffMode()`.
The older `loadGlobalConstraints(...)` returns numerical values only and does not
change either installed setting. `setDefaultGlobalConstraints(...)` changes only
the numbers; `setDefaultHandoffMode(...)` changes only the mode.

Rotation interpolation uses ordered geometric progress independently of early
translation handoffs. A join continues from the previously requested heading;
PID and slew limits still control actual motion. There is no trajectory or
trapezoidal motion-profile controller.

With zero final minimum translation velocity, translation is commanded to zero
at position tolerance, and the path completes when the applicable heading tolerance
is also met. Completion does not wait for measured or commanded velocity to settle. With a positive final minimum, the path completes at
the position tolerance with best-effort rotation and retains its achieved
velocity output for the next command. It does not jump instantly to the
minimum. Cancellation and faults stop output. Teams must deliberately handle
what runs after a rolling exit.

Tank ignores intermediate authored rotations. At position tolerance it switches
directly to the last waypoint's body heading, with zero forward speed. A rolling tank exit skips that
stationary alignment. Swerve/mecanum can rotate while translating.

A tank can only travel the way it faces, so its forward speed request is scaled by the cosine of the
heading error (never below zero). The robot slows while it turns toward the requested direction and
pivots in place when it is more than 90 degrees off, rather than carrying full speed through a turn it
cannot make.

Tank limiting selects forward speed and turn rate jointly by the approximately closest next
velocity vector, subject to angular slew and the combined forward/cornering
acceleration limit. Apart from the heading-alignment scaling above, it does not
prioritize turn rate or automatically lower the speed request for tighter turns. The editor uses the same limiter with ideal,
PID-free guidance. This one-step choice can sustain a saturated turn instead of
temporarily turning less to make room for braking; test your paths and controller
tuning, especially high-speed bends. It is not a guarantee of path convergence.

The standalone public `TankRateLimiter.limit(...)` accepts robot-relative
`ChassisVelocities` requests and previous state, timestep, translation/angular
acceleration and speed limits, and `DriveDirection`. It returns new velocities
with `vy = 0`, leaving inputs unchanged. Its Javadoc includes a complete call
with units. `dt` and limits must be finite and positive. It ignores input `vy`;
wheel limits and kinematics remain the drivetrain's responsibility. Unlike
`HolonomicRateLimiter`, the tank utility does not take field-relative velocities.

## Tank driving direction

The editor's **Drive forward** / **Drive backward** buttons save exported robot
behavior. Preview and generation use that same direction:

```json
"tank_drive_direction": "backward"
```

Resolution is **explicit command override → saved path direction → Forward**.
Older files without the property remain Forward. The editor migrates an older
`preview.tank_direction` only when the new property is absent, then removes the
duplicate metadata value. Invalid JSON direction values produce a loading error.

```java
var saved = paths.build(path);
var forward = paths.build(path).withTankDriveDirection(DriveDirection.FORWARD);
var backward = paths.build(path).withTankDriveDirection(DriveDirection.BACKWARD);
path.setTankDriveDirection(DriveDirection.BACKWARD);
DriveDirection direction = path.getTankDriveDirection();
```

Backward means rear-first travel through the same element order. It changes
neither authored headings nor transforms nor reset behavior. Swerve/mecanum
ignore the saved property; explicitly requesting Backward on a holonomic
command is an invalid configuration.

## Event commands

Register keys during robot setup, using the selected framework adapter:

```java
FollowPath.registerEventTrigger("intake", intakeCommand);
FollowPath.registerEventTrigger("setGoal", () -> intake.setGoal(goal));
```

Reached events are queued in path order and dispatched by the default scheduler
outside the follower, normally one cycle later. Final-segment events are retained
when a path finishes inside its endpoint tolerance. An event command can outlive
the follower and its surrounding path sequence. WPILib still enforces ordinary
requirements and scope rules; scheduling an already-running command does not
necessarily restart it. Runnable callbacks must not block the robot loop.

Canceling a follower removes only that execution's pending events. Already
scheduled commands belong to the robot application's lifecycle. On a whole-auto
abort or mode transition, a team using global cancellation can do:

```java
Scheduler.getDefault().cancelAll();
FollowPath.clearPendingEventTriggers();
```

V2 dispatches independently of the active button loop. It uses its scheduler and
`FollowPathV2.clearPendingEventTriggers()`.
Teams with other commands to preserve should cancel only their owned commands.

## Existing telemetry and field display

`paths.withTelemetry(table)` sends existing `FollowPath/...` signals to an
application-owned WPILib `TelemetryTable` in subsequently built commands.
For example, a robot with an existing DataLog can create its table with
`new TelemetryTable(new DataLogTelemetryBackend(log, ""))`.
Logging callbacks remain supported. This does not add a second logger,
tuning interface or new library metrics.

`BLineField.drawPath(field, path)` and its named overload still display paths
on `Field2d`. In WPILib 2027, use `org.wpilib.smartdashboard.Field2d` and the
new telemetry API to publish the existing widget with `table.log("Field", field)`
in your periodic logging. The robot review examples demonstrate framework
setup and lifecycle wiring.

## Imports and internal structure

The beta groups public types by responsibility:

| Package under `bline` | Public application API |
| --- | --- |
| `path` | `Path` and its nested elements/constraints, `ProjectDefaults`, `HandoffMode`, `DriveDirection` |
| `commands` | `FollowPath`, `FollowPathV2`, `BLineCommandsV2` |
| `following` | `DriveType`, `HolonomicRateLimiter`, `TankRateLimiter` |
| `field` | `BLineField`, `FlippingUtil` |

Update older flat-package imports to these packages. Builder arguments and fluent
execution options retain the same signatures. Both command adapters still share
one control implementation; swerve and mecanum share holonomic control.

**Root package change.** BLine 2027.0.0-beta.2 and earlier, including the stable
2026 release, use the root package `frc.robot.lib.BLine`. This beta line now uses
`bline`. From an earlier beta, replace `frc.robot.lib.BLine.` with `bline.` in
your imports, for example `import bline.commands.FollowPathV2;`; class names,
subpackages and signatures are unchanged. From 2026, use the table above. The
old root was inside the template robot package, which
[OpModeRobot scans](#opmoderobot-projects) at startup.

The former `ChassisRateLimiter` utility is now
`bline.following.HolonomicRateLimiter`. Its `limit(...)` arguments
and limiting behavior are unchanged.

`PreparedPath` and `FollowerSession` are internal bridges between packages, not
supported configuration APIs for robot code. Their Java-public visibility is
needed across package boundaries. The parser, controllers, traversal helpers,
and event queue remain package-private. The former public `JsonUtils` and raw
resolved-constraint inspection APIs have no supported direct replacements; use
the authored `Path` API for loading and editing.
