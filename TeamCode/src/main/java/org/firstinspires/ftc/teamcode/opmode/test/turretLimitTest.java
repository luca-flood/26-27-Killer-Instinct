package org.firstinspires.ftc.teamcode.opmode.test;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextTeleop(name = "Turret Limit Test", group = "Tests")
public class turretLimitTest extends NextOpMode {

    private final KillerInstinctRobot robot;

    public turretLimitTest(KillerInstinctRobot robot) {
        super(robot);
        this.robot = robot;
        robot.turret.initializeForward(hardwareMap);
    }

    @Override
    public void periodic() {
        telemetry.addData("Turret Position: (Ticks)", robot.turret.getPos());
    }
}
