package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import dev.nextftc.robot.opmode.NextTeleop;

@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextTeleop(name = "Blue TeleOp", group = "TeleOp")
public final class BlueTeleOp extends fullTestNextFTC {
    public BlueTeleOp(KillerInstinctRobot robot) {
        super(robot, true);
    }
}
