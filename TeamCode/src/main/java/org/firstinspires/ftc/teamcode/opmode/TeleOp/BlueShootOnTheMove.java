package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Blue Shoot on the Move", group = "Tests")
public final class BlueShootOnTheMove extends ShootOnTheMove {
    public BlueShootOnTheMove(KillerInstinctRobot robot) {
        super(robot, true);
    }
}
