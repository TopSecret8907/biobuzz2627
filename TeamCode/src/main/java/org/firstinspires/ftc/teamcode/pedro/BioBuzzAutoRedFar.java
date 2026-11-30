package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Red Far", group = "BioBuzz")
public final class BioBuzzAutoRedFar extends BioBuzzAutoFar {
    public BioBuzzAutoRedFar() {
        super(Alliance.RED, HiveSide.AUDIENCE);
    }
}
