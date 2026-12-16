package org.firstinspires.ftc.teamcode.pedroPathing.Paths;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.follower.api.PoseFactory;
import org.firstinspires.ftc.teamcode.follower.follower.Follower;
import org.firstinspires.ftc.teamcode.follower.math.Pose;
import org.firstinspires.ftc.teamcode.follower.paths.Path;
import org.firstinspires.ftc.teamcode.follower.utils.Angle;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.Field.Alliance;
import org.firstinspires.ftc.teamcode.pedroPathing.PoseStore;

import java.util.Arrays;
import java.util.List;

import static org.firstinspires.ftc.teamcode.follower.api.Paths.*;

/**
 * Close auto, PATHING ONLY: the same route as CloseAuto (start -> firstStop -> park, with
 * the same waits) but no shooter, no intake and no actions. Only the drivetrain and the
 * Pinpoint are used, so it runs on a bare drive base too.
 *
 * One class for both alliances: BlueClosePaths only says which alliance it is (a red version
 * would be the same few lines with Alliance.RED), and poses() holds each alliance's poses
 * (red is blue turned 180 degrees).
 *
 * The route is a list of legs: each one waits, drives one path, then waits again.
 * Edit the route in route(). Everything below the route runs it and should rarely need changes.
 */
public abstract class ClosePathAuto extends LinearOpMode {

    /** BLUE or RED: the only thing the two auto classes decide. */
    protected abstract Alliance alliance();

    // =================================================================
    //  SETTINGS
    // =================================================================
    private static final double DRIVE_POWER = 0.7;   // max power while driving along a path
    private static final double START_DELAY = 0.0;   // s after START before the first leg

    // Defaults for every leg. Override any of them per leg in route().
    private static final double WAIT_BEFORE     = 0.0;   // s, pause before driving
    private static final double WAIT_AFTER      = 0.2;   // s, pause after arriving
    private static final double TIMEOUT         = 5.0;   // s, max time to reach the end
    private static final double POS_TOL         = 1.5;   // in, close enough to the end
    private static final double HEADING_TOL     = 5.0;   // deg, close enough to the end heading
    private static final double TIMEOUT_POS_TOL = 4.0;   // in, still ok to continue at timeout

    // =================================================================
    //  POSES  (same as CloseAuto; one set per alliance, the field is turned 180 deg)
    //    Blue: facing 270 (toward the audience). Driver's left = +x, forward = -y.
    //    Red:  facing  90 (away from the audience). Driver's left = -x, forward = +y.
    //    firstStop = start + 25 in left, 17 in forward.  park = firstStop + 10 in left, 54 in forward.
    // =================================================================
    private final PoseFactory p = PoseFactory.degrees();

    private Pose start, firstStop, park;   // set in poses(), once the alliance is known

    private void poses() {
        if (alliance() == Alliance.BLUE) {
            start     = p.of(95, 137, 270);
            firstStop = p.of(120, 120, 270);
            park      = p.of(130, 66, 270);
        } else {
            start     = p.of(47, 8, 90);     // measured: the red spot that matches blue's start
            firstStop = p.of(22, 25, 90);
            park      = p.of(12, 79, 90);
        }
    }

    // =================================================================
    //  ROUTE - one entry per leg
    //    .waitBefore(s) / .waitAfter(s)   pause before driving / after arriving
    //    .timeout(s) .posTol(in) .headingTol(deg) .timeoutPosTol(in)
    // =================================================================
    private List<Leg> route() {
        return Arrays.asList(
                new Leg("To firstStop", line(start, firstStop).constant(firstStop))
                        .waitBefore(2.0)             // CloseAuto shoots here first; this keeps the 2 s wait
                        .waitAfter(0.0),

                new Leg("To park", line(firstStop, park).constant(park))
                        .waitBefore(3.0)             // 3 s at firstStop before driving on

                // The route ends here: the robot stops at park.
        );
    }

    private static class Leg {
        final String name;
        final Path path;
        final Pose end;
        double waitBefore = WAIT_BEFORE, waitAfter = WAIT_AFTER, timeout = TIMEOUT;
        double posTol = POS_TOL, headingTol = Math.toRadians(HEADING_TOL), timeoutPosTol = TIMEOUT_POS_TOL;

        Leg(String name, Path path) {
            this.name = name;
            this.path = path.with(Constants.foresightConfig.maxDrivePower.at(DRIVE_POWER));
            this.end = path.endPose();
        }

        Leg waitBefore(double s)       { waitBefore = s; return this; }
        Leg waitAfter(double s)        { waitAfter = s; return this; }
        Leg timeout(double s)          { timeout = s; return this; }
        Leg posTol(double in)          { posTol = in; return this; }
        Leg headingTol(double deg)     { headingTol = Math.toRadians(deg); return this; }
        Leg timeoutPosTol(double in)   { timeoutPosTol = in; return this; }
    }

    // =================================================================
    //  RUNNER
    // =================================================================
    private enum Phase { WAIT_BEFORE, DRIVE, WAIT_AFTER, DONE }

    private Phase phase = Phase.WAIT_BEFORE;
    private int legIndex = 0;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private String lastArrival = "-";
    private String failedLeg = "None";

    @Override
    public void runOpMode() throws InterruptedException {
        poses();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(start);
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        List<Leg> route = route();

        telemetry.addData("Alliance", alliance());
        telemetry.addData("Start pose", String.format("%.1f, %.1f, %.0f deg", start.x(), start.y(), Math.toDegrees(start.heading())));
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        phaseTimer.reset();

        while (opModeIsActive()) {
            follower.update();
            Pose pose = follower.pose();
            PoseStore.save(pose, alliance());   // so the TeleOp can carry on from wherever this ends
            Leg leg = phase == Phase.DONE ? null : route.get(legIndex);
            double t = phaseTimer.seconds();

            switch (phase) {
                case WAIT_BEFORE: {
                    double tw = t - (legIndex == 0 ? START_DELAY : 0);   // START_DELAY holds off the whole first leg
                    if (tw >= leg.waitBefore) {
                        follower.follow(leg.path);
                        setPhase(Phase.DRIVE);
                    }
                    break;
                }

                case DRIVE: {
                    double dist = pose.distance(leg.end);
                    double headErr = Math.abs(Angle.error(pose.heading(), leg.end.heading()));
                    if (dist <= leg.posTol && headErr <= leg.headingTol) {
                        arrive(leg, "close enough");
                    } else if (t >= leg.timeout && dist <= leg.timeoutPosTol) {
                        arrive(leg, "timeout, near end");
                    } else if (t >= leg.timeout) {
                        failedLeg = leg.name;   // too far off to trust the rest of the route
                        setPhase(Phase.DONE);
                    }
                    break;
                }

                case WAIT_AFTER:
                    if (t >= leg.waitAfter) {
                        legIndex++;
                        setPhase(legIndex < route.size() ? Phase.WAIT_BEFORE : Phase.DONE);
                    }
                    break;

                case DONE:
                    follower.manual(0, 0, 0);
                    break;
            }

            telemetryM.addData("Alliance", alliance());
            telemetryM.addData("X", pose.x());
            telemetryM.addData("Y", pose.y());
            telemetryM.addData("Heading", Math.toDegrees(pose.heading()));
            telemetryM.addData("Leg", leg == null ? "DONE" : (legIndex + 1) + "/" + route.size() + " " + leg.name);
            telemetryM.addData("Phase", phase);
            telemetryM.addData("Phase time (s)", t);
            telemetryM.addData("Distance to end", leg == null ? 0 : pose.distance(leg.end));
            telemetryM.addData("Last arrival", lastArrival);
            telemetryM.addData("Failed leg", failedLeg);
            telemetryM.update(telemetry);
        }
    }

    private void arrive(Leg leg, String reason) {
        lastArrival = leg.name + ": " + reason;
        setPhase(Phase.WAIT_AFTER);
    }

    private void setPhase(Phase next) {
        phase = next;
        phaseTimer.reset();
    }
}
