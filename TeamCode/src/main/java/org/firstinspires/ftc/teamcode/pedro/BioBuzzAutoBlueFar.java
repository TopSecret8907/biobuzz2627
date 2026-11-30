package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Blue Far", group = "BioBuzz")
public final class BioBuzzAutoBlueFar extends BioBuzzAutoFar {
    public BioBuzzAutoBlueFar() {
        super(Alliance.BLUE, HiveSide.SCORING);
    }
}
