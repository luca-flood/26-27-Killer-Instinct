package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Meet 3 Red TeleOp", group = "TeleOp")
public final class RedShootOnTheMove extends ShootOnTheMove {
    public RedShootOnTheMove(KillerInstinctRobot robot) {
        super(robot, false);
    }
}
