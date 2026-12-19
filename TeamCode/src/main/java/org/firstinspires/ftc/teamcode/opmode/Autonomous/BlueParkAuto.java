package org.firstinspires.ftc.teamcode.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Blue Park Auto", group = "Autonomous")
public final class BlueParkAuto extends ParkAuto {
    public BlueParkAuto(KillerInstinctRobot robot) {
        super(robot, true);
    }
}