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
 * Camera check for BIOBUZZ: is the Limelight alive, and is it seeing the HIVE tags?
 * No drive motors or odometry are used, so you can push the robot around by hand.
 *
 * HIVE tags (manual 9.9): 4 tags per CELL, stuck on the CELL's bottom, facing the floor.
 *   30-33  red  CELL, far side (opposite the audience)
 *   34-37  red  CELL, audience side
 *   38-41  blue CELL, audience side
 *   42-45  blue CELL, far side
 *
 * What to check, in order:
 *  1. "Connected" and "Running" are true and FPS is above 0. If not: check the USB
 *     cable and that the device is named "limelight" in the config.
 *  2. Pipeline type says fiducial / AprilTag. If not, dpad up / down to the right
 *     pipeline (then put that number in PIPELINE).
 *  3. Drive to each spot you shoot from. Every HIVE tag in view is listed with its
 *     CELL. If it says "NOT a HIVE tag", the pipeline is picking up other tags: set
 *     its ID filter to 30-45 in the Limelight web UI.
 *  4. When both CELLs of a HIVE are in view, "Up CELL (guess)" names the one whose
 *     tags are higher in the image. Tip the HIVE by hand and make sure the guess flips.
 *  5. "Dist (in)" only shows when Full 3D is on (Advanced tab) with the tag size set
 *     to 3.25 in (82.55 mm). Tape-measure one to check it.
 *
 * Controls (gamepad 1): dpad up / down = next / previous pipeline.
 */
@TeleOp(name = "Camera Test: Hive Tags", group = "Test")
public class HiveTagTest extends LinearOpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 4;                  // same pipeline as "Limelight Tag Localization"
    public static double MAX_STALENESS_MS = 100;     // older than this = feed is frozen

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

        // Average vertical angle (ty) of each CELL's tags: the higher CELL is the up one.
        double[] tySum = new double[Cell.values().length];
        int[] count = new int[Cell.values().length];

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            Cell cell = cellFor(id);
            String where = cell == null ? "NOT a HIVE tag" : cell.label + " CELL";

            String line = String.format("tx %.1f  ty %.1f  area %.2f%%",
                    tag.getTargetXDegrees(), tag.getTargetYDegrees(), tag.getTargetArea());
            double distIn = distanceIn(tag);
            if (distIn > 0) line += String.format("  dist %.1f in", distIn);
            t.addData("Tag " + id + " (" + where + ")", line);

            if (cell != null) {
                tySum[cell.ordinal()] += tag.getTargetYDegrees();
                count[cell.ordinal()]++;
            }
        }

        t.addLine("----- HIVEs -----");
        showHive(t, "Red HIVE", Cell.RED_FAR, Cell.RED_AUDIENCE, tySum, count);
        showHive(t, "Blue HIVE", Cell.BLUE_FAR, Cell.BLUE_AUDIENCE, tySum, count);
    }

    private void showHive(TelemetryManager t, String name, Cell a, Cell b, double[] tySum, int[] count) {
        int na = count[a.ordinal()], nb = count[b.ordinal()];
        String seen = a.label + ": " + na + " tags, " + b.label + ": " + nb + " tags";
        if (na == 0 && nb == 0) {
            t.addData(name, "not in view");
        } else if (na == 0 || nb == 0) {
            t.addData(name, seen + "  (need both CELLs to guess which is up)");
        } else {
            double tyA = tySum[a.ordinal()] / na, tyB = tySum[b.ordinal()] / nb;
            Cell up = tyA > tyB ? a : b;
            t.addData(name, seen);
            t.addData(name + " up CELL (guess)", String.format("%s  (ty %.1f vs %.1f)", up.label,
                    Math.max(tyA, tyB), Math.min(tyA, tyB)));
        }
    }

    /** Camera-to-tag distance in inches, or -1 if Full 3D is off (pose comes back all zeros). */
    private static double distanceIn(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getCameraPoseTargetSpace();
        if (pose == null) return -1;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        double d = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return d < 1e-3 ? -1 : d;
    }
}
