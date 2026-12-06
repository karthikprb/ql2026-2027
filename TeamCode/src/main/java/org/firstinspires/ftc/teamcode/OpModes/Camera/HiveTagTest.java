package org.firstinspires.ftc.teamcode.OpModes.Camera;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/*
 * Camera check for BIOBUZZ: is the Limelight alive, is it seeing the HIVE tags, and
 * which CELL of each HIVE is up? No drive motors or odometry are used, so you can push
 * the robot around by hand.
 *
 * HIVE tags (manual 9.9): 4 tags per CELL, stuck on the CELL's bottom, facing the floor.
 *   30-33  red  CELL, far side (opposite the audience)
 *   34-37  red  CELL, audience side
 *   38-41  blue CELL, audience side
 *   42-45  blue CELL, far side
 *
 * HOW "UP" IS FOUND: the Limelight (Full 3D) gives each tag's height above the floor.
 * The up CELL sits several inches higher than the down one, so ONE CELL in view is
 * enough: if it's up, the other CELL of that HIVE is down, and the other way round.
 * The height doesn't change as the robot turns, so this works from any angle.
 *
 * What to check, in order:
 *  1. "Connected" and "Running" are true and FPS is above 0. If not: check the USB
 *     cable and that the device is named "limelight" in the config.
 *  2. Pipeline type says fiducial / AprilTag. If not, dpad up / down to the right
 *     pipeline (then put that number in PIPELINE).
 *  3. Drive to each spot you shoot from. Every HIVE tag in view is listed with its
 *     CELL. If it says "NOT a HIVE tag", set the pipeline's ID filter to 30-45.
 *  4. Each tag shows "h", its height in inches. If it shows "h --", turn on Full 3D
 *     (Advanced tab) and fill in the camera pose (forward / side / up / pitch / yaw).
 *  5. Check the height is steady: park under one CELL, then drive closer and farther.
 *     It should stay within about 2 in. If it drifts with distance, the camera's Up or
 *     Pitch in the Limelight web UI is wrong. Fix that before step 6.
 *  6. CALIBRATE UP_HEIGHT_IN: write down a CELL's height while it's up, tip the HIVE by
 *     hand, write it down while it's down. Set UP_HEIGHT_IN halfway between the two.
 *     Then tip the HIVE back and forth and make sure the "up" CELL follows it.
 *
 * Controls (gamepad 1): dpad up / down = next / previous pipeline.
 */
@TeleOp(name = "Camera Test: Hive Tags", group = "Test")
public class HiveTagTest extends LinearOpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 4;                  // same pipeline as "Limelight Tag Localization"
    public static double MAX_STALENESS_MS = 100;     // older than this = feed is frozen

    // A CELL whose tags are higher than this (inches above the floor) is UP.
    // PLACEHOLDER: starts at the HIVE's pivot height (43.95 in). Set it halfway between a
    // CELL's measured up and down heights (step 6 above).
    public static double UP_HEIGHT_IN = 44;

    private enum Cell {
        RED_FAR("Red far"), RED_AUDIENCE("Red audience"),
        BLUE_AUDIENCE("Blue audience"), BLUE_FAR("Blue far");

        final String label;
        Cell(String label) { this.label = label; }
    }

    /** The CELL a tag ID is on, or null if it isn't a HIVE tag. */
    private static Cell cellFor(int id) {
        if (id >= 30 && id <= 33) return Cell.RED_FAR;
        if (id >= 34 && id <= 37) return Cell.RED_AUDIENCE;
        if (id >= 38 && id <= 41) return Cell.BLUE_AUDIENCE;
        if (id >= 42 && id <= 45) return Cell.BLUE_FAR;
        return null;
    }

    // Per CELL, refilled every loop: tags seen, and the sum / count of their heights.
    private final int[] tagCount = new int[Cell.values().length];
    private final double[] heightSum = new double[Cell.values().length];
    private final int[] heightCount = new int[Cell.values().length];

    @Override
    public void runOpMode() {
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        int pipeline = PIPELINE;
        limelight.pipelineSwitch(pipeline);
        limelight.start();   // start in init so you can check the feed before pressing play

        while (opModeInInit()) {
            telemetryM.addLine("Press play to see tags. Status before start:");
            showStatus(telemetryM, limelight, pipeline);
            telemetryM.update(telemetry);
        }

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) {
                pipeline = Math.min(9, pipeline + 1);
                limelight.pipelineSwitch(pipeline);
            }
            if (gamepad1.dpadDownWasPressed()) {
                pipeline = Math.max(0, pipeline - 1);
                limelight.pipelineSwitch(pipeline);
            }

            showStatus(telemetryM, limelight, pipeline);
            showTags(telemetryM, limelight.getLatestResult());
            telemetryM.update(telemetry);
        }

        limelight.stop();
    }

    private void showStatus(TelemetryManager t, Limelight3A limelight, int pipeline) {
        t.addData("Connected", limelight.isConnected());
        t.addData("Running", limelight.isRunning());
        LLStatus status = limelight.getStatus();
        if (status != null) {
            t.addData("FPS", status.getFps());
            t.addData("Temp (C) / CPU (%)", String.format("%.0f / %.0f", status.getTemp(), status.getCpu()));
            t.addData("Pipeline", pipeline + " asked, " + status.getPipelineIndex()
                    + " running (" + status.getPipelineType() + ")");
        }
    }

    private void showTags(TelemetryManager t, LLResult result) {
        java.util.Arrays.fill(tagCount, 0);
        java.util.Arrays.fill(heightSum, 0);
        java.util.Arrays.fill(heightCount, 0);

        t.addLine("----- Tags -----");
        if (result == null) {
            t.addData("Result", "none yet (camera still starting?)");
            return;
        }
        double staleness = result.getStaleness();
        t.addData("Result age (ms)", String.format("%.0f%s", staleness,
                staleness > MAX_STALENESS_MS ? "  STALE: feed may be frozen" : ""));
        t.addData("Latency (ms)", String.format("%.0f",
                result.getCaptureLatency() + result.getTargetingLatency()));

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (!result.isValid() || tags == null || tags.isEmpty()) {
            t.addData("Tags", "none in view");
            return;
        }
        t.addData("Tags in view", tags.size());

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            Cell cell = cellFor(id);
            String where = cell == null ? "NOT a HIVE tag" : cell.label + " CELL";

            double heightIn = tagHeightIn(tag);
            String line = String.format("h %s  tx %.1f  ty %.1f  area %.3f%%",
                    Double.isNaN(heightIn) ? "--" : String.format("%.1f in", heightIn),
                    tag.getTargetXDegrees(), tag.getTargetYDegrees(), tag.getTargetArea());
            t.addData("Tag " + id + " (" + where + ")", line);

            if (cell != null) {
                tagCount[cell.ordinal()]++;
                if (!Double.isNaN(heightIn)) {
                    heightSum[cell.ordinal()] += heightIn;
                    heightCount[cell.ordinal()]++;
                }
            }
        }

        t.addLine("----- CELLs (up if higher than " + UP_HEIGHT_IN + " in) -----");
        for (Cell cell : Cell.values()) {
            int i = cell.ordinal();
            if (tagCount[i] == 0) continue;
            if (heightCount[i] == 0) {
                t.addData(cell.label, tagCount[i] + " tags, no height: turn on Full 3D and set the camera pose");
            } else {
                double h = heightSum[i] / heightCount[i];
                t.addData(cell.label, String.format("%s  (height %.1f in, %d tags)",
                        h > UP_HEIGHT_IN ? "UP" : "DOWN", h, heightCount[i]));
            }
        }

        t.addLine("----- HIVEs -----");
        showHive(t, "Red HIVE", Cell.RED_FAR, Cell.RED_AUDIENCE);
        showHive(t, "Blue HIVE", Cell.BLUE_FAR, Cell.BLUE_AUDIENCE);
    }

    /** TRUE / FALSE if the CELL's tags were seen with a height this loop, null if not. */
    private Boolean isUp(Cell cell) {
        int i = cell.ordinal();
        if (heightCount[i] == 0) return null;
        return heightSum[i] / heightCount[i] > UP_HEIGHT_IN;
    }

    private void showHive(TelemetryManager t, String name, Cell a, Cell b) {
        Boolean aUp = isUp(a), bUp = isUp(b);
        if (aUp == null && bUp == null) {
            t.addData(name, "no CELL with a height in view");
        } else if (aUp != null && bUp != null) {
            if (!aUp.equals(bUp)) {
                t.addData(name, (aUp ? a : b).label + " CELL up  (both CELLs agree)");
            } else {
                t.addData(name, "both CELLs read " + (aUp ? "UP" : "DOWN")
                        + ": UP_HEIGHT_IN needs calibrating");
            }
        } else {
            Cell seen = aUp != null ? a : b;
            Cell other = seen == a ? b : a;
            boolean seenUp = aUp != null ? aUp : bUp;
            t.addData(name, (seenUp ? seen : other).label + " CELL up  (from the "
                    + seen.label + " CELL)");
        }
    }

    /**
     * The tag's height above the floor in inches (tag position in robot space, Z = up),
     * or NaN if Full 3D is off (the pose comes back all zeros).
     */
    private static double tagHeightIn(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseRobotSpace();
        if (pose == null) return Double.NaN;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        if (Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 1e-3) return Double.NaN;
        return p.z;
    }
}
