package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.states.PivotState;

@Config
public class ArmTuning {
    public static double pivotDownPosition = 0.0;
    public static double pivotUpPosition = 110.0;
    public static double slideOutPosition = 19.8;
    public static double slideInPosition = 0.0;

    public static double slideHighBasketPosition = slideOutPosition;
    public static double slideLowBasketPosition = 0.0;
    public static double slideHighChamberPosition = 0.0;
    public static double slideLowChamberPosition = 0.0;
    public static double slideSubmersiblePosition = 0.0;
    public static double pivotDepositBackPosition = 98.0;
    public static double pivotDepositFrontPosition = 88.6;
    public static double pivotMiddlePosition = 90.0;
    public static double pivotHorizontalPosition = 19.2;

    public static double pivotTolerance = 1.0;
    public static double slideTolerance = 0.5;
}
