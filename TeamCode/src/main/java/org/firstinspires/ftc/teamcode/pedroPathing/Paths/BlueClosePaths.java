package org.firstinspires.ftc.teamcode.pedroPathing.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedroPathing.Field.Alliance;

/** Blue close auto, pathing only (no shooter or intake). The whole auto is in ClosePathAuto. */
@Autonomous(name = "Blue Close (paths only)")
public class BlueClosePaths extends ClosePathAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
