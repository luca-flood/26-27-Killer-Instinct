package org.firstinspires.ftc.teamcode.opmode.test;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextTeleop;

@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextTeleop(name = "Blue Regression Shot Test", group = "Tests")
public final class BlueRegressionShotTest extends RegressionShotTest {
    public BlueRegressionShotTest(KillerInstinctRobot robot) {
        super(robot, true);
    }
}
