package org.firstinspires.ftc.teamcode.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Red Park Auto", group = "Autonomous")
public final class RedParkAuto extends ParkAuto {
    public RedParkAuto(KillerInstinctRobot robot) {
        super(robot, false);
    }
}