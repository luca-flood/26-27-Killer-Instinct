package org.firstinspires.ftc.teamcode.opmode.test;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Blue Shooter Regression", group = "Tests")
public final class BlueShooterRegression extends ShooterRegression {
    public BlueShooterRegression(KillerInstinctRobot robot) {
        super(robot, true);
    }
}
