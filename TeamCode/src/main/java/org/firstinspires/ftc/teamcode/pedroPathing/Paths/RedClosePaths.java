package org.firstinspires.ftc.teamcode.pedroPathing.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedroPathing.Field.Alliance;

/** Red close auto, pathing only (no shooter or intake). The whole auto is in ClosePathAuto. */
@Autonomous(name = "Red Close (paths only)")
public class RedClosePaths extends ClosePathAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
