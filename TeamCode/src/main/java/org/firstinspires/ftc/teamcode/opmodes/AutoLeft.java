package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.states.Alliance;
import org.firstinspires.ftc.teamcode.states.Side;

@Autonomous
public class AutoLeft extends Auto {
    public AutoLeft() {
        super(Alliance.BLUE, Side.LEFT);
    }
}
