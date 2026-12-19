package org.firstinspires.ftc.teamcode.opmode.test;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextTeleop;

@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextTeleop(name = "Red Shooter Regression", group = "Tests")
public final class RedShooterRegression extends ShooterRegression {
    public RedShooterRegression(KillerInstinctRobot robot) {
        super(robot, false);
    }
}
