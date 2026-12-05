package org.firstinspires.ftc.teamcode.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Red Auto", group = "Autonomous")
public final class RedAuto extends AllianceAuto {
    public RedAuto(KillerInstinctRobot robot) {
        super(robot, false);
    }
}
