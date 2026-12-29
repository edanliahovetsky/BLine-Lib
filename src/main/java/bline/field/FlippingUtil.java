package bline.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Moves field-relative values between the two alliances' sides of the field.
 *
 * <p>Everything here uses WPILib's 2027 field coordinates: the origin is the center of the field,
 * +X points toward the blue alliance wall, +Y points left when facing +X, and a heading of zero
 * faces the blue wall. Flipping therefore does not depend on the size of the field. Every transform
 * is its own inverse.
 *
 * <p>Adapted from PathPlanner's
 * <a href="https://github.com/mjansen4857/pathplanner/blob/main/pathplannerlib/src/main/java/com/pathplanner/lib/util/FlippingUtil.java">FlippingUtil</a>.
 */
public class FlippingUtil {
  /**
   * The symmetry of the current field, used by every flip including {@link
   * bline.path.Path#setFlipped(boolean)}. Set it once, in the robot constructor.
   */
  public static FieldSymmetry symmetryType = FieldSymmetry.kRotational;

  /** Enum representing the different types of field symmetry */
  public enum FieldSymmetry {
    /**
     * Field is rotationally symmetric. i.e. the red alliance side is the blue alliance side rotated
     * by 180 degrees
     */
    kRotational,
    /** The red alliance side is the blue alliance side reflected across the field's center line */
    kMirrored
  }

  /**
   * Flip a field position to the other side of the field, using {@link #symmetryType}
   *
   * @param pos The position to flip
   * @return The flipped position
   */
  public static Translation2d flipFieldPosition(Translation2d pos) {
    return flipFieldPosition(pos, symmetryType);
  }

  /**
   * Flip a field position to the other side of a field with the given symmetry
   *
   * @param pos The position to flip
   * @param symmetry The symmetry of the field
   * @return The flipped position
   */
  public static Translation2d flipFieldPosition(Translation2d pos, FieldSymmetry symmetry) {
    return switch (symmetry) {
      case kMirrored -> new Translation2d(-pos.getX(), pos.getY());
      case kRotational -> new Translation2d(-pos.getX(), -pos.getY());
    };
  }

  /**
   * Flip a field rotation to the other side of the field, using {@link #symmetryType}
   *
   * @param rotation The rotation to flip
   * @return The flipped rotation
   */
  public static Rotation2d flipFieldRotation(Rotation2d rotation) {
    return flipFieldRotation(rotation, symmetryType);
  }

  /**
   * Flip a field rotation to the other side of a field with the given symmetry
   *
   * @param rotation The rotation to flip
   * @param symmetry The symmetry of the field
   * @return The flipped rotation
   */
  public static Rotation2d flipFieldRotation(Rotation2d rotation, FieldSymmetry symmetry) {
    return switch (symmetry) {
      case kMirrored -> Rotation2d.PI.minus(rotation);
      case kRotational -> rotation.minus(Rotation2d.PI);
    };
  }

  /**
   * Flip a field pose to the other side of the field, using {@link #symmetryType}
   *
   * @param pose The pose to flip
   * @return The flipped pose
   */
  public static Pose2d flipFieldPose(Pose2d pose) {
    return new Pose2d(
        flipFieldPosition(pose.getTranslation()), flipFieldRotation(pose.getRotation()));
  }

  /**
   * Mirror a field position across the line joining the centers of the two alliance walls.
   *
   * <p>This performs {@code y -> -y} while leaving {@code x} unchanged.
   *
   * @param pos The position to mirror
   * @return The mirrored position
   */
  public static Translation2d mirrorFieldPosition(Translation2d pos) {
    return new Translation2d(pos.getX(), -pos.getY());
  }

  /**
   * Mirror a field rotation across the line joining the centers of the two alliance walls.
   *
   * <p>This performs {@code theta -> -theta}.
   *
   * @param rotation The rotation to mirror
   * @return The mirrored rotation
   */
  public static Rotation2d mirrorFieldRotation(Rotation2d rotation) {
    return Rotation2d.fromRadians(-rotation.getRadians());
  }

  /**
   * Mirror a field pose across the line joining the centers of the two alliance walls.
   *
   * @param pose The pose to mirror
   * @return The mirrored pose
   */
  public static Pose2d mirrorFieldPose(Pose2d pose) {
    return new Pose2d(
        mirrorFieldPosition(pose.getTranslation()), mirrorFieldRotation(pose.getRotation()));
  }

  /**
   * Flip field relative chassis speeds for the other side of the field, using {@link #symmetryType}
   *
   * @param fieldSpeeds Field relative chassis speeds
   * @return Flipped speeds
   */
  public static ChassisVelocities flipFieldSpeeds(ChassisVelocities fieldSpeeds) {
    return switch (symmetryType) {
      case kMirrored -> new ChassisVelocities(
          -fieldSpeeds.vx,
          fieldSpeeds.vy,
          -fieldSpeeds.omega);
      case kRotational -> new ChassisVelocities(
          -fieldSpeeds.vx,
          -fieldSpeeds.vy,
          fieldSpeeds.omega);
    };
  }

  /**
   * Flip an array of drive feedforwards for the other side of the field. Only does anything if
   * mirrored symmetry is used
   *
   * @param feedforwards Array of drive feedforwards
   * @return The flipped feedforwards
   */
  public static double[] flipFeedforwards(double[] feedforwards) {
    return switch (symmetryType) {
      case kMirrored -> {
        if (feedforwards.length == 4) {
          yield new double[] {feedforwards[1], feedforwards[0], feedforwards[3], feedforwards[2]};
        } else if (feedforwards.length == 2) {
          yield new double[] {feedforwards[1], feedforwards[0]};
        }
        yield feedforwards; // idk
      }
      case kRotational -> feedforwards;
    };
  }

  /**
   * Flip an array of drive feedforward X components for the other side of the field. Only does
   * anything if mirrored symmetry is used
   *
   * @param feedforwardXs Array of drive feedforward X components
   * @return The flipped feedforward X components
   */
  public static double[] flipFeedforwardXs(double[] feedforwardXs) {
    return flipFeedforwards(feedforwardXs);
  }

  /**
   * Flip an array of drive feedforward Y components for the other side of the field. Only does
   * anything if mirrored symmetry is used
   *
   * @param feedforwardYs Array of drive feedforward Y components
   * @return The flipped feedforward Y components
   */
  public static double[] flipFeedforwardYs(double[] feedforwardYs) {
    var flippedFeedforwardYs = flipFeedforwards(feedforwardYs);
    return switch (symmetryType) {
      case kMirrored -> {
        // Y directions also need to be inverted
        for (int i = 0; i < flippedFeedforwardYs.length; ++i) {
          flippedFeedforwardYs[i] *= -1;
        }
        yield flippedFeedforwardYs;
      }
      case kRotational -> flippedFeedforwardYs;
    };
  }
}
