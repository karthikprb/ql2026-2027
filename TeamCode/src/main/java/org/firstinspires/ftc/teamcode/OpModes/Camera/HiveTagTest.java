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

import java.util.Arrays;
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
 * HOW "UP" IS FOUND: each tag's height above the floor. The up CELL sits several inches
 * higher than the down one, so ONE CELL in view is enough: if it's up, the other CELL of
 * that HIVE is down, and the other way round.
 *
 * The height is worked out HERE, from the tag's position relative to the camera (Full 3D)
 * plus CAMERA_UP_IN and CAMERA_PITCH_DEG below. It does not use the Limelight's camera
 * pose (LL Forward / Right / Up / Roll / Pitch / Yaw), so which way the camera faces
 * (forward, side) doesn't matter. The Limelight's own number is shown as "LL" only to
 * compare. Assumes the camera is mounted upright (not rolled onto its side).
 *
 * MEMORY: a CELL often drops out of view when it tips down. Each CELL keeps its last
 * known state until the camera sees it again:
 *   - Lost while UP and steady (e.g. the robot turned away) -> stays UP.
 *   - Lost after its height dropped more than FALL_DROP_IN from its highest reading
 *     (it was falling when the tags went out of view) -> marked DOWN.
 *   - Seen again -> the live reading replaces whatever was remembered.
 * The two CELLs of a HIVE are ALWAYS opposite (one up, one down). The CELL with the newest
 * information decides: a CELL in view beats a remembered one, then the most recently seen
 * CELL wins, and the other CELL is set to the opposite ("opposite of ..."). If both CELLs
 * are in view and read the same, the one farther from UP_HEIGHT_IN is trusted (and the
 * HIVE line says to check UP_HEIGHT_IN). Gamepad 1 X forgets everything.
 *
 * What to check, in order:
 *  1. "Connected" and "Running" are true and FPS is above 0. If not: check the USB
 *     cable and that the device is named "limelight" in the config.
 *  2. Pipeline type says fiducial / AprilTag. If not, dpad up / down to the right
 *     pipeline (then put that number in PIPELINE).
 *  3. Drive to each spot you shoot from. Every HIVE tag in view is listed with its
 *     CELL. If it says "NOT a HIVE tag", set the pipeline's ID filter to 30-45.
 *  4. Each tag shows "h", its height in inches. If it shows "h --", turn on Full 3D
 *     (Advanced tab) and set the tag size to 82.55 mm.
 *     "cam" is the tag's position from the camera in inches: z = straight out (about the
 *     tape-measured distance), y = NEGATIVE when the tag is above the image center.
 *  5. Set CAMERA_UP_IN (lens height) and CAMERA_PITCH_DEG (tilt up) from the robot.
 *     Then park under one CELL and push the robot closer and farther: the height should
 *     stay within about 2 in.
 *       - Reads HIGHER from farther away -> lower CAMERA_PITCH_DEG a few degrees.
 *       - Reads LOWER from farther away  -> raise CAMERA_PITCH_DEG.
 *       - Steady but off by a fixed amount -> fix CAMERA_UP_IN.
 *     Fix this before step 6.
 *  6. CALIBRATE UP_HEIGHT_IN: write down a CELL's height while it's up, tip the HIVE by
 *     hand, write it down while it's down. Set UP_HEIGHT_IN halfway between the two.
 *     Then tip the HIVE back and forth and make sure the "up" CELL follows it.
 *  7. Check the memory: with the CELL up, tip the HIVE so it falls out of view. Its line
 *     should switch to "DOWN (lost while falling ...)". If it stays UP, lower FALL_DROP_IN.
 *     Then turn the robot away from an UP CELL: it should stay UP ("out of view").
 *
 * Controls (gamepad 1): dpad up / down = next / previous pipeline, X = forget all CELLs.
 */
@TeleOp(name = "Camera Test: Hive Tags", group = "Test")
public class HiveTagTest extends LinearOpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 4;                  // same pipeline as "Limelight Tag Localization"
    public static double MAX_STALENESS_MS = 100;     // older than this = feed is frozen, its tags are ignored

    // Where the camera is, for the height math (step 5).
    public static double CAMERA_UP_IN = 7;           // lens center height above the floor, inches
    public static double CAMERA_PITCH_DEG = 45;      // tilt UP from level, degrees (0 = level, 90 = straight up)

    // A CELL whose tags are higher than this (inches above the floor) is UP.
    // PLACEHOLDER: starts at the HIVE's pivot height (43.95 in). Set it halfway between a
    // CELL's measured up and down heights (step 6 above).
    public static double UP_HEIGHT_IN = 44;

    // Memory (step 7).
    public static double FALL_DROP_IN = 4;           // lost after dropping this far below its highest reading = DOWN
    public static double NEW_SIGHTING_MS = 500;      // out of view longer than this = the next sighting starts fresh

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

    /** What we last knew about one CELL. */
    private static class CellMemory {
        Boolean up = null;                  // null = never seen
        boolean inView = false;             // seen with a height this loop
        double peakHeight = Double.NaN;     // highest height during the current sighting
        double lastHeight = Double.NaN;     // height the last time it was seen
        long lastSeenMs = 0;
        String why = "";                    // "live", "out of view" or "lost while falling"
        boolean inferred = false;           // true = state set as the opposite of the other CELL
        Cell inferredFrom = null;
    }

    private static final int CELLS = Cell.values().length;

    // Per CELL, refilled every loop: tags seen, and the sum / count of their heights.
    private final int[] tagCount = new int[CELLS];
    private final double[] heightSum = new double[CELLS];
    private final int[] heightCount = new int[CELLS];

    private final CellMemory[] memory = new CellMemory[CELLS];

    @Override
    public void runOpMode() {
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        forgetAll();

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
            if (gamepad1.xWasPressed()) forgetAll();

            showStatus(telemetryM, limelight, pipeline);
            readTags(telemetryM, limelight.getLatestResult());

            long now = System.currentTimeMillis();
            for (Cell cell : Cell.values()) updateMemory(cell, now);
            String redNote = resolveHive(Cell.RED_FAR, Cell.RED_AUDIENCE);
            String blueNote = resolveHive(Cell.BLUE_FAR, Cell.BLUE_AUDIENCE);
            showCells(telemetryM, now);

            telemetryM.addLine("----- HIVEs -----");
            showHive(telemetryM, "Red HIVE", Cell.RED_FAR, Cell.RED_AUDIENCE, redNote);
            showHive(telemetryM, "Blue HIVE", Cell.BLUE_FAR, Cell.BLUE_AUDIENCE, blueNote);
            telemetryM.update(telemetry);
        }

        limelight.stop();
    }

    private void forgetAll() {
        for (int i = 0; i < CELLS; i++) memory[i] = new CellMemory();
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

    /** Lists the tags in view and fills tagCount / heightSum / heightCount for this loop. */
    private void readTags(TelemetryManager t, LLResult result) {
        Arrays.fill(tagCount, 0);
        Arrays.fill(heightSum, 0);
        Arrays.fill(heightCount, 0);

        t.addLine("----- Tags -----");
        if (result == null) {
            t.addData("Result", "none yet (camera still starting?)");
            return;
        }
        double staleness = result.getStaleness();
        boolean stale = staleness > MAX_STALENESS_MS;
        t.addData("Result age (ms)", String.format("%.0f%s", staleness,
                stale ? "  STALE: feed may be frozen, tags ignored" : ""));
        t.addData("Latency (ms)", String.format("%.0f",
                result.getCaptureLatency() + result.getTargetingLatency()));

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (stale || !result.isValid() || tags == null || tags.isEmpty()) {
            t.addData("Tags", stale ? "ignored (stale)" : "none in view");
            return;
        }
        t.addData("Tags in view", tags.size());

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            Cell cell = cellFor(id);
            String where = cell == null ? "NOT a HIVE tag" : cell.label + " CELL";

            double heightIn = tagHeightIn(tag);
            double llHeightIn = llTagHeightIn(tag);
            Position cam = cameraSpaceIn(tag);
            String line = String.format("h %s (LL %s)  cam x %s  tx %.1f  ty %.1f  area %.3f%%",
                    inches(heightIn), inches(llHeightIn),
                    cam == null ? "--" : String.format("%.0f y %.0f z %.0f", cam.x, cam.y, cam.z),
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
    }

    /** Updates one CELL's memory from this loop's tags (see MEMORY at the top). */
    private void updateMemory(Cell cell, long now) {
        int i = cell.ordinal();
        CellMemory m = memory[i];
        if (heightCount[i] > 0) {
            double h = heightSum[i] / heightCount[i];
            boolean newSighting = !m.inView && now - m.lastSeenMs > NEW_SIGHTING_MS;
            m.peakHeight = (newSighting || Double.isNaN(m.peakHeight)) ? h : Math.max(m.peakHeight, h);
            m.lastHeight = h;
            m.up = h > UP_HEIGHT_IN;
            m.inView = true;
            m.lastSeenMs = now;
            m.why = "live";
            m.inferred = false;
        } else if (m.inView) {
            // Just went out of view. If it was falling, it's DOWN; otherwise keep what we had.
            m.inView = false;
            if (m.lastHeight < m.peakHeight - FALL_DROP_IN) {
                m.up = false;
                m.why = "lost while falling";
                m.inferred = false;
            } else {
                m.why = "out of view";
            }
        }
    }

    private void showCells(TelemetryManager t, long now) {
        t.addLine("----- CELLs (up if higher than " + UP_HEIGHT_IN + " in) -----");
        for (Cell cell : Cell.values()) {
            int i = cell.ordinal();
            CellMemory m = memory[i];
            if (tagCount[i] > 0 && heightCount[i] == 0) {
                t.addData(cell.label, tagCount[i] + " tags, no height: turn on Full 3D (Advanced tab)");
            } else if (m.up == null) {
                t.addData(cell.label, "not seen yet");
            } else if (m.inferred) {
                t.addData(cell.label, (m.up ? "UP" : "DOWN") + "  (opposite of the "
                        + m.inferredFrom.label + " CELL)");
            } else if (m.inView) {
                t.addData(cell.label, String.format("%s  (live, height %.1f in, %d tags)",
                        m.up ? "UP" : "DOWN", m.lastHeight, heightCount[i]));
            } else {
                t.addData(cell.label, String.format("%s  (%s %.1f s ago, last height %.1f in)",
                        m.up ? "UP" : "DOWN", m.why, (now - m.lastSeenMs) / 1000.0, m.lastHeight));
            }
        }
    }

    /**
     * Makes the HIVE's two CELLs opposite: picks the CELL with the newest information and
     * sets the other one to its opposite. Returns a note for the HIVE line ("" if none).
     */
    private String resolveHive(Cell a, Cell b) {
        CellMemory ma = memory[a.ordinal()], mb = memory[b.ordinal()];
        boolean aUsable = ma.up != null && !ma.inferred;
        boolean bUsable = mb.up != null && !mb.inferred;
        if (!aUsable && !bUsable) return "";

        String note = "";
        boolean useA;
        if (aUsable && bUsable && ma.inView && mb.inView && ma.up.equals(mb.up)) {
            // Both live and both say the same: trust the one farther from the threshold.
            useA = Math.abs(ma.lastHeight - UP_HEIGHT_IN) >= Math.abs(mb.lastHeight - UP_HEIGHT_IN);
            note = ", both read " + (ma.up ? "UP" : "DOWN") + ": check UP_HEIGHT_IN";
        } else {
            // Newest information wins: a CELL in view beats a remembered one, then the latest seen.
            useA = aUsable && (!bUsable || ma.inView
                    || (!mb.inView && ma.lastSeenMs >= mb.lastSeenMs));
        }

        CellMemory src = useA ? ma : mb;
        CellMemory other = useA ? mb : ma;
        other.up = !src.up;
        other.inferred = true;
        other.inferredFrom = useA ? a : b;
        return note;
    }

    private void showHive(TelemetryManager t, String name, Cell a, Cell b, String note) {
        CellMemory ma = memory[a.ordinal()], mb = memory[b.ordinal()];
        if (ma.up == null || mb.up == null) {
            t.addData(name, "not seen yet");
            return;
        }
        Cell upCell = ma.up ? a : b;
        Cell src = ma.inferred ? b : a;
        CellMemory m = memory[src.ordinal()];
        t.addData(name, upCell.label + " CELL up  (" + (m.inView ? "live" : "remembered")
                + ", from the " + src.label + " CELL" + note + ")");
    }

    /**
     * The tag's height above the floor in inches, from its position relative to the camera
     * and CAMERA_UP_IN / CAMERA_PITCH_DEG. NaN if Full 3D is off.
     *
     * Camera space: +x right, +y DOWN, +z straight out of the lens. Tilting the camera up by
     * pitch p turns "up in the image" (-y) and "straight out" (z) toward the real up
     * direction, so the tag is (-y cos p + z sin p) above the lens.
     */
    private static double tagHeightIn(LLResultTypes.FiducialResult tag) {
        Position p = cameraSpaceIn(tag);
        if (p == null) return Double.NaN;
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        return CAMERA_UP_IN + (-p.y * Math.cos(pitch) + p.z * Math.sin(pitch));
    }

    /** The tag's position from the camera in inches, or null if Full 3D is off (all zeros). */
    private static Position cameraSpaceIn(LLResultTypes.FiducialResult tag) {
        return nonZeroInches(tag.getTargetPoseCameraSpace());
    }

    /** The Limelight's own height (tag in robot space, Z = up, uses the web UI camera pose). */
    private static double llTagHeightIn(LLResultTypes.FiducialResult tag) {
        Position p = nonZeroInches(tag.getTargetPoseRobotSpace());
        return p == null ? Double.NaN : p.z;
    }

    private static Position nonZeroInches(Pose3D pose) {
        if (pose == null) return null;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        if (Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 1e-3) return null;
        return p;
    }

    private static String inches(double v) {
        return Double.isNaN(v) ? "--" : String.format("%.1f in", v);
    }
}
