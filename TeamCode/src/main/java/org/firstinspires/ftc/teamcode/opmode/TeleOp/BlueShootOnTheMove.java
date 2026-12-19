package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Meet 3 Blue TeleOp", group = "TeleOp")
public final class BlueShootOnTheMove extends ShootOnTheMove {
    public BlueShootOnTheMove(KillerInstinctRobot robot) {
        super(robot, true);
    }
}
