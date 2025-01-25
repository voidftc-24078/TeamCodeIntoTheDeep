package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.states.Alliance;
import org.firstinspires.ftc.teamcode.states.Side;

@Autonomous
public class AutoRight extends Auto {
    public AutoRight() {
        super(Alliance.BLUE, Side.RIGHT);
    }
}
