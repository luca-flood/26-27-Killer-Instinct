package org.firstinspires.ftc.teamcode.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Blue Auto", group = "Autonomous")
public final class BlueAuto extends AllianceAuto {
    public BlueAuto(KillerInstinctRobot robot) {
        super(robot, true);
    }
}
