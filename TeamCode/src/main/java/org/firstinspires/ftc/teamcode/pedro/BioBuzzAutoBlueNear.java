package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Blue Near", group = "BioBuzz")
public final class BioBuzzAutoBlueNear extends BioBuzzAutoNear {
    public BioBuzzAutoBlueNear() {
        super(Alliance.BLUE, HiveSide.AUDIENCE);
    }
}
