package org.firstinspires.ftc.teamcode.Components;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.follower.math.Pose;

/**
 * Everything about the HIVE AprilTags in one place, shared by "Camera Test: Hive Tags",
 * "Camera Test: Vision Pose", and later TeleOp / auto:
 *   - which CELL each tag ID is on
 *   - where each CELL's tag sticker is on the field, UP and DOWN
 *   - where the camera is on the robot
 *   - the math: tag height, tag offset from the camera, and robot field x / y from a tag.
 *
 * Field frame = the Pedro frame: inches, (0, 0) at the audience-left (A1) corner, +x toward
 * the blue side, +y away from the audience, heading counter-clockwise from +x.
 * Robot frame: +x forward, +y left.
 * Camera space (Limelight): +x right, +y DOWN, +z straight out of the lens.
 *
 * @Configurable: every public static number shows up under "HiveTags" in Panels.
 */
@Configurable
public class HiveTags {

    // =================================================================
    //  CAMERA ON THE ROBOT
    // =================================================================
    public static double CAMERA_UP_IN = 7;           // lens center height above the floor, inches
    public static double CAMERA_PITCH_DEG = 45;      // tilt UP from level (0 = level, 90 = straight up)
    public static double CAMERA_FORWARD_IN = 0;      // lens ahead of the robot center (+) or behind (-)
    public static double CAMERA_LEFT_IN = -6;        // lens left of the robot center (+) or right (-)
    public static double CAMERA_YAW_DEG = 90;        // way the lens faces: 0 forward, +90 left, -90 right, 180 back

    // =================================================================
    //  UP / DOWN
    // =================================================================
    // A CELL whose tags are higher than this (inches above the floor) is UP. Set it halfway
    // between a CELL's measured up and down heights ("Camera Test: Hive Tags", step 6).
    public static double UP_HEIGHT_IN = 44;

    // =================================================================
    //  TAG STICKER SPOTS ON THE FIELD (field inches)
    //    The floor spot straight below the CENTER of each CELL's 4-tag sticker, once with
    //    that CELL UP and once with it DOWN. Measure with a plumb line or a laser level
    //    pointed straight up, from the A1 (audience-left) corner.
    //    Red far and blue far UP: measured roughly (y = 88; each sticker is about 6 in past
    //    its CELL's opening, which Shooter aims at, y = 81.4).
    //    Audience CELLs UP: mirrored around the pivot (y = 72), not measured yet (PLACEHOLDER).
    //    All DOWN spots are copies of UP (PLACEHOLDER until measured).
    // =================================================================
    public static double RED_FAR_UP_X = 60,    RED_FAR_UP_Y = 88;
    public static double RED_FAR_DOWN_X = 60,  RED_FAR_DOWN_Y = 88;
    public static double RED_AUD_UP_X = 60,    RED_AUD_UP_Y = 56;
    public static double RED_AUD_DOWN_X = 60,  RED_AUD_DOWN_Y = 56;
    public static double BLUE_FAR_UP_X = 84,   BLUE_FAR_UP_Y = 88;
    public static double BLUE_FAR_DOWN_X = 84, BLUE_FAR_DOWN_Y = 88;
    public static double BLUE_AUD_UP_X = 84,   BLUE_AUD_UP_Y = 56;
    public static double BLUE_AUD_DOWN_X = 84, BLUE_AUD_DOWN_Y = 56;

    // =================================================================
    //  CELLS AND TAG IDS (manual 9.9)
    // =================================================================
    public enum Cell {
        RED_FAR("Red far"), RED_AUDIENCE("Red audience"),
        BLUE_AUDIENCE("Blue audience"), BLUE_FAR("Blue far");

        public final String label;
        Cell(String label) { this.label = label; }
    }

    /** The CELL a tag ID is on, or null if it isn't a HIVE tag. */
    public static Cell cellFor(int id) {
        if (id >= 30 && id <= 33) return Cell.RED_FAR;
        if (id >= 34 && id <= 37) return Cell.RED_AUDIENCE;
        if (id >= 38 && id <= 41) return Cell.BLUE_AUDIENCE;
        if (id >= 42 && id <= 45) return Cell.BLUE_FAR;
        return null;
    }

    /** Field x of the CELL's tag sticker, in its UP or DOWN state. */
    public static double spotX(Cell cell, boolean up) {
        switch (cell) {
            case RED_FAR:       return up ? RED_FAR_UP_X : RED_FAR_DOWN_X;
            case RED_AUDIENCE:  return up ? RED_AUD_UP_X : RED_AUD_DOWN_X;
            case BLUE_AUDIENCE: return up ? BLUE_AUD_UP_X : BLUE_AUD_DOWN_X;
            default:            return up ? BLUE_FAR_UP_X : BLUE_FAR_DOWN_X;
        }
    }

    /** Field y of the CELL's tag sticker, in its UP or DOWN state. */
    public static double spotY(Cell cell, boolean up) {
        switch (cell) {
            case RED_FAR:       return up ? RED_FAR_UP_Y : RED_FAR_DOWN_Y;
            case RED_AUDIENCE:  return up ? RED_AUD_UP_Y : RED_AUD_DOWN_Y;
            case BLUE_AUDIENCE: return up ? BLUE_AUD_UP_Y : BLUE_AUD_DOWN_Y;
            default:            return up ? BLUE_FAR_UP_Y : BLUE_FAR_DOWN_Y;
        }
    }

    // =================================================================
    //  MATH
    // =================================================================

    /** The tag's position from the camera in inches, or null if Full 3D is off (all zeros). */
    public static Position cameraSpaceIn(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null) return null;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        if (Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 1e-3) return null;
        return p;
    }

    /**
     * Height above the floor of a point at camera-space (x, y, z) inches. Tilting the camera
     * up by pitch p turns "up in the image" (-y) and "straight out" (z) toward real up.
     */
    public static double heightIn(double y, double z) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        return CAMERA_UP_IN + (-y * Math.cos(p) + z * Math.sin(p));
    }

    /** How far out along the floor, in the direction the camera faces, the point is (inches). */
    public static double outIn(double y, double z) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        return z * Math.cos(p) + y * Math.sin(p);
    }

    /** How far to the camera's right the point is (inches). */
    public static double rightIn(double x) {
        return x;
    }

    /**
     * The robot's field pose, from one tag spot seen by the camera.
     *
     * @param out        how far out the spot is from the camera, along the floor (outIn)
     * @param right      how far to the camera's right the spot is (rightIn)
     * @param headingRad robot heading on the field (from the Pinpoint)
     * @param spotX      the spot's field x
     * @param spotY      the spot's field y
     * @return robot center x / y, with the given heading
     */
    public static Pose robotPoseFromTag(double out, double right, double headingRad,
                                        double spotX, double spotY) {
        // Spot relative to the robot center, robot frame (+x forward, +y left).
        double yaw = Math.toRadians(CAMERA_YAW_DEG);
        double rx = CAMERA_FORWARD_IN + out * Math.cos(yaw) + right * Math.sin(yaw);
        double ry = CAMERA_LEFT_IN + out * Math.sin(yaw) - right * Math.cos(yaw);

        // Turn into field directions and step back from the spot to the robot center.
        double c = Math.cos(headingRad), s = Math.sin(headingRad);
        double fx = rx * c - ry * s;
        double fy = rx * s + ry * c;
        return new Pose(spotX - fx, spotY - fy, headingRad);
    }

    /** Where the camera lens is on the field, given the robot's field pose. */
    public static Pose cameraFieldPose(Pose robot) {
        double c = Math.cos(robot.heading()), s = Math.sin(robot.heading());
        double x = robot.x() + CAMERA_FORWARD_IN * c - CAMERA_LEFT_IN * s;
        double y = robot.y() + CAMERA_FORWARD_IN * s + CAMERA_LEFT_IN * c;
        return new Pose(x, y, robot.heading() + Math.toRadians(CAMERA_YAW_DEG));
    }
}
