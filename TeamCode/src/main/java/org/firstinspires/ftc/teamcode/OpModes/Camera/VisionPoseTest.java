package org.firstinspires.ftc.teamcode.OpModes.Camera;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Components.HiveTags;
import org.firstinspires.ftc.teamcode.Components.HiveTags.Cell;
import org.firstinspires.ftc.teamcode.follower.hardware.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.follower.math.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

/*
 * Where does the camera think the robot is? Shows the field x / y worked out from the HIVE
 * tags next to the Pinpoint's x / y, without changing anything. No drive motors: push the
 * robot by hand.
 *
 * How it works, for each CELL in view (all its visible tags averaged):
 *   1. Its height says whether the CELL is UP or DOWN (HiveTags.UP_HEIGHT_IN), which picks
 *      the field spot of its tag sticker (HiveTags.*_UP_X / *_DOWN_X ...).
 *   2. The tags' position from the camera gives "out" (along the floor, the way the camera
 *      faces) and "right".
 *   3. The Pinpoint heading turns that into field directions, and stepping back from the
 *      sticker spot gives the robot center. The camera's heading is NOT used.
 *
 * SET UP FIRST (all in HiveTags, editable in Panels):
 *   - CAMERA_FORWARD_IN / CAMERA_LEFT_IN: lens position from the robot center.
 *   - CAMERA_YAW_DEG: way the lens faces (0 forward, +90 left side, -90 right side).
 *   - The 8 sticker spots (*_UP_X/Y, *_DOWN_X/Y). Until they're measured the vision x / y
 *     will be off by however wrong the placeholders are.
 *   - START_X_IN / START_Y_IN / START_HEADING_DEG below: where the robot really is at play.
 *     The HEADING must be right (measure it), the Pinpoint heading is what the math uses.
 *
 * CHECKS:
 *   1. "out" should match a tape measure from the lens to the spot below the sticker.
 *   2. Turn the robot in place: the vision robot x / y should stay put. If it swings in a
 *      circle, CAMERA_YAW_DEG or CAMERA_FORWARD_IN / CAMERA_LEFT_IN is wrong.
 *   3. Push the robot around: "off from Pinpoint" should stay within about 2-3 in.
 *   Readings while the HIVE is tipping are meaningless (the sticker is between its spots).
 *
 * Controls (gamepad 1): A = move the Pinpoint x / y to the vision x / y (heading kept),
 *                       B = reset the Pinpoint to the START pose.
 */
@Configurable
@TeleOp(name = "Camera Test: Vision Pose", group = "Test")
public class VisionPoseTest extends LinearOpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 4;
    public static double MAX_STALENESS_MS = 100;

    // Where the robot is at play: tile (4.5, 5.5) = (108, 132) in, front facing the blue
    // side wall (0 deg), so the right-side camera (CAMERA_YAW_DEG -90) looks at the audience.
    public static double START_X_IN = 108;
    public static double START_Y_IN = 132;
    public static double START_HEADING_DEG = 0;

    private static final int CELLS = Cell.values().length;

    @Override
    public void runOpMode() {
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        PinpointLocalizer odo = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);

        while (opModeInInit()) {
            telemetryM.addLine("Put the robot at the START pose, then press play.");
            telemetryM.addData("START", String.format("x %.1f  y %.1f  heading %.0f",
                    START_X_IN, START_Y_IN, START_HEADING_DEG));
            telemetryM.update(telemetry);
        }
        odo.setPose(startPose());

        double[] sumX = new double[CELLS], sumY = new double[CELLS], sumZ = new double[CELLS];
        int[] count = new int[CELLS];

        while (opModeIsActive()) {
            odo.update();
            Pose pinpoint = odo.pose();

            if (gamepad1.bWasPressed()) odo.setPose(startPose());

            telemetryM.addData("Pinpoint", String.format("x %.1f  y %.1f  heading %.1f",
                    pinpoint.x(), pinpoint.y(), Math.toDegrees(pinpoint.heading())));

            // Average the camera-space position of each CELL's visible tags.
            java.util.Arrays.fill(sumX, 0);
            java.util.Arrays.fill(sumY, 0);
            java.util.Arrays.fill(sumZ, 0);
            java.util.Arrays.fill(count, 0);

            LLResult result = limelight.getLatestResult();
            boolean fresh = result != null && result.isValid()
                    && result.getStaleness() <= MAX_STALENESS_MS;
            if (fresh) {
                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                if (tags != null) {
                    for (LLResultTypes.FiducialResult tag : tags) {
                        Cell cell = HiveTags.cellFor(tag.getFiducialId());
                        Position p = HiveTags.cameraSpaceIn(tag);
                        if (cell == null || p == null) continue;
                        int i = cell.ordinal();
                        sumX[i] += p.x;
                        sumY[i] += p.y;
                        sumZ[i] += p.z;
                        count[i]++;
                    }
                }
            }

            Pose best = null;
            int bestCount = 0;
            boolean anyCell = false;
            for (Cell cell : Cell.values()) {
                int i = cell.ordinal();
                if (count[i] == 0) continue;
                anyCell = true;
                double x = sumX[i] / count[i], y = sumY[i] / count[i], z = sumZ[i] / count[i];

                double h = HiveTags.heightIn(y, z);
                boolean up = h > HiveTags.UP_HEIGHT_IN;
                double out = HiveTags.outIn(y, z);
                double right = HiveTags.rightIn(x);
                double spotX = HiveTags.spotX(cell, up), spotY = HiveTags.spotY(cell, up);

                Pose robot = HiveTags.robotPoseFromTag(out, right, pinpoint.heading(), spotX, spotY);
                Pose camera = HiveTags.cameraFieldPose(robot);
                double dx = robot.x() - pinpoint.x(), dy = robot.y() - pinpoint.y();

                telemetryM.addLine("----- " + cell.label + " CELL -----");
                telemetryM.addData("Seen", String.format("%d tags, %s (height %.1f in), spot (%.1f, %.1f)",
                        count[i], up ? "UP" : "DOWN", h, spotX, spotY));
                telemetryM.addData("From camera", String.format("out %.1f in, right %.1f in", out, right));
                telemetryM.addData("Robot (vision)", String.format("x %.1f  y %.1f", robot.x(), robot.y()));
                telemetryM.addData("Camera (vision)", String.format("x %.1f  y %.1f", camera.x(), camera.y()));
                telemetryM.addData("Off from Pinpoint", String.format("dx %.1f  dy %.1f  (%.1f in)",
                        dx, dy, Math.hypot(dx, dy)));

                if (count[i] > bestCount) {
                    bestCount = count[i];
                    best = robot;
                }
            }
            if (!anyCell) {
                telemetryM.addData("Vision", fresh ? "no HIVE tag in view" : "no fresh result (stale or none)");
            }

            if (gamepad1.aWasPressed() && best != null) {
                odo.setPose(new Pose(best.x(), best.y(), pinpoint.heading()));
            }

            telemetryM.update(telemetry);
        }

        limelight.stop();
    }

    private static Pose startPose() {
        return new Pose(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));
    }
}
