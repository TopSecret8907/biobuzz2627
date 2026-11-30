package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Red Near", group = "BioBuzz")
public final class BioBuzzAutoRedNear extends BioBuzzAutoNear {
    public BioBuzzAutoRedNear() {
        super(Alliance.RED, HiveSide.SCORING);
    }
}
